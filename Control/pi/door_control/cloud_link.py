"""AWS IoT Core 이벤트 전송 — 클라우드 단계(normal/warning/danger/fault)가 바뀔 때만 보낸다.

    cloud = CloudLink(endpoint=..., thing="elevator_pi_01")
    for m in outputs:                                       # 상태 머신이 내보낸 메시지 목록
        cloud.on_message(m, floor=bridge.link.snapshot.get("fl"))   # 즉시 반환 (전송은 별도 스레드)
    cloud.update_status(pipeline.sm, bridge.link, rescue)   # 안전 루프 한 바퀴마다. 바뀐 것만 보냄
    cloud.close()

상태(대시보드용, elevator/<thing>/status): 층·방향·문·카·빔·ESP32 하트비트·출발층 복귀·Reset Lock·단계.
  값이 바뀔 때만 보낸다 (주기 전송 없음). IoT Rule 이 elevator_status 테이블에 기기당 한 줄로 덮어쓴다.
  방향은 프로토콜에 없어서 이동 중 층이 바뀌는 쪽으로 정한다 (첫 층을 지나기 전에는 "moving").

클라우드 단계 (ESP32 로 보내는 상태 + fault)
  DANGER_MOVING → danger   (빔 끊김 + 비전 확인 → 비상정지·출발층 복귀)
  SLOW_OBSERVE  → warning  (이동 중 빔만 끊김 → 감속·관찰)
  FAULT         → fault
  나머지        → normal   (DOOR_OPEN, MONITORING, 그리고 비전 단독 WARNING: 오탐이 많아 Pi 에서만 경보)

보내는 것: 단계가 바뀐 StateChange 만. 시작(normal→warning), 악화(warning→danger), 해제(→normal), 고장 발생·해제.
          danger 에서 벗어나는 것은 관리자 리셋뿐이고 ESP32 는 이를 비상정지 해제로 받으므로 trigger=emergency_reset 으로 싣는다
          (리셋 순간 비전 경고가 남아 있으면 상태 머신의 reason 은 "pose" 같은 경고 근거가 되기 때문). normal 안에서의 변화(문 열림·닫힘, 비전 경고)는 보내지 않는다.
토픽     : elevator/<thing>/event  (IoT Rule 이 device_id·timestamp·expire_at 을 붙여 DynamoDB elevator_events 에 저장)
시간     : msg.ts 는 door_common.now() (monotonic 초) 기준이어야 한다. 보낼 때 벽시계 ms(event_ts)로 바꾼다.
          Pi 시계는 NTP 로 맞춰 둔다.

전송은 별도 스레드가 한다. 연결이 안 되거나 끊겨도 on_message() 는 막히지 않으므로 안전 루프에 영향이 없다.
연결 전에 생긴 이벤트는 큐(최대 max_queue)에 쌓였다가 연결되면 보낸다. 연결 뒤 끊김은 SDK 가 다시 연결하며 보낸다.

손으로 시험하기:
    python -m door_control.cloud_link --dry-run                # 네트워크 없이 보낼 내용만 출력
    python -m door_control.cloud_link --ride                   # 대시보드 시험: 운행 한 번 (상태 + 이벤트)
    python -m door_control.cloud_link --endpoint xxxxx-ats.iot.ap-northeast-2.amazonaws.com
설정은 인자 대신 환경변수로도 줄 수 있다: AWS_IOT_ENDPOINT, AWS_IOT_THING, AWS_IOT_CERT_DIR
"""
from __future__ import annotations

import argparse
import json
import os
import queue
import sys
import threading
import time
from typing import Any, Dict, Optional

from door_common.messages import StateChange, now

SCHEMA = 1
CLOUD_LEVEL = {"DANGER_MOVING": "danger", "SLOW_OBSERVE": "warning", "FAULT": "fault"}   # 나머지는 normal
ACTION = {"danger": "emergency_stop_return", "warning": "slow_down", "fault": "fault_notify", "normal": "resume"}
CERT_FILES = ("AmazonRootCA1.pem", "device.cert.pem", "device.private.key")


def cloud_level(state: str) -> str:
    return CLOUD_LEVEL.get(state, "normal")


class StatusTracker:
    """대시보드용 현재 상태. 바뀐 경우에만 페이로드를 돌려준다. 입출력 없음 (테스트용으로 분리)."""

    def __init__(self):
        self.last: Optional[Dict[str, Any]] = None
        self._floor: Optional[int] = None
        self._dir = "stop"

    def update(self, state: str, door: Optional[str], car: Optional[str], floor: Optional[int],
               beam_broken: bool, beam_latched: bool, esp32_up: Optional[bool], rescue: Optional[str],
               wall_ms: int) -> Optional[Dict[str, Any]]:
        if car != "moving":
            d = "stop"
        elif floor is not None and self._floor is not None and floor != self._floor:
            d = "up" if floor > self._floor else "down"
        else:
            d = self._dir if self._dir in ("up", "down") else "moving"
        if floor is not None:
            self._floor = floor
        self._dir = d
        st = {"level": cloud_level(state), "state": state, "floor": floor, "dir": d, "door": door, "car": car,
              "beam": {"broken": bool(beam_broken), "latched": bool(beam_latched)},
              "esp32": esp32_up, "rescue": rescue or "none", "reset_lock": state == "DANGER_MOVING"}
        if st == self.last:
            return None
        self.last = st
        return {**st, "status_ts": wall_ms, "v": SCHEMA}


def clip_key(thing: str, event_id: str, event_ts: int) -> str:
    """danger 클립의 S3 위치. 이벤트에 먼저 싣고, 클립은 clip_recorder 가 나중에 같은 위치로 올린다."""
    day = time.strftime("%Y/%m/%d", time.gmtime(event_ts / 1000 + 9 * 3600))    # 한국 날짜
    return f"clips/{thing}/{day}/{event_id}.mp4"


def to_event(msg: Any, wall_now: float, mono_now: float, thing: str = "elevator_pi_01",
             floor: Optional[int] = None) -> Optional[Dict[str, Any]]:
    """보낼 메시지면 페이로드(dict), 아니면 None. 입출력 없음 (테스트용으로 분리)."""
    if not isinstance(msg, StateChange):
        return None
    prev, event = cloud_level(msg.prev), cloud_level(msg.state)
    if prev == event:
        return None
    ev = msg.evidence or {}
    hits = ev.get("danger", [])                                         # ["beam"] (관리자 리셋 전까지 래치된 빔 끊김)
    event_ts = int(round((wall_now - (mono_now - msg.ts)) * 1000))      # 상태가 바뀐 벽시계 시각 (ms)
    event_id = f"{thing}-{event_ts}"                                    # 중복 제거 · 클립 파일 이름용
    out = {
        "event_id": event_id,
        "event_ts": event_ts,
        "event": event,
        "prev": prev,
        "state": msg.state,
        "trigger": "emergency_reset" if prev == "danger" else msg.reason,
        "car": {"moving": ev.get("car") == "moving", "floor": floor},
        "beam": {"broken": any(h.startswith("beam") for h in hits)},
        "vision": {"pose_level": ev.get("pose_level", 0)},
        "action": ACTION[event],
        "v": SCHEMA,
    }
    if event == "danger":
        out["clip_key"] = clip_key(thing, event_id, event_ts)
    return out


class CloudLink:
    def __init__(self, endpoint: str, thing: str = "elevator_pi_01", cert_dir: Optional[str] = None,
                 max_queue: int = 100, verbose: bool = True):
        self.endpoint = endpoint
        self.thing = thing
        self.topic = f"elevator/{thing}/event"
        self.status_topic = f"elevator/{thing}/status"
        self.status = StatusTracker()
        self.status_sent = 0
        self.cert_dir = os.path.expanduser(cert_dir or f"~/.aws-iot/{thing}")
        missing = [f for f in CERT_FILES if not os.path.isfile(os.path.join(self.cert_dir, f))]
        if missing:
            raise FileNotFoundError(f"인증서 없음: {self.cert_dir} / {missing}")
        self.verbose = verbose
        self.connected = False
        self.sent = 0
        self.dropped = 0
        self._q: "queue.Queue[Optional[tuple]]" = queue.Queue(maxsize=max_queue)   # ("event"|"status", dict)
        self._conn = None
        self._closed = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _log(self, text: str) -> None:
        if self.verbose:
            print(f"[cloud] {text}")

    # ------------------------------------------------------------ 안전 루프에서 부르는 쪽
    def on_message(self, msg: Any, floor: Optional[int] = None) -> Optional[Dict[str, Any]]:
        """보낼 메시지면 큐에 넣고 페이로드를 돌려준다. 막히지 않는다."""
        ev = to_event(msg, time.time(), now(), self.thing, floor)
        if ev is not None:
            self._put(("event", ev))
        return ev

    def update_status(self, sm: Any, link: Any = None, rescue: Optional[str] = None) -> Optional[Dict[str, Any]]:
        """대시보드 상태. sm = SafetyStateMachine, link = Esp32Link (없으면 None), rescue = 마지막 rescue 값.
        바뀐 것이 있을 때만 큐에 넣고 페이로드를 돌려준다. 막히지 않는다."""
        i = sm.inp
        st = self.status.update(sm.state, i.door, i.car, (link.snapshot.get("fl") if link else None),
                                i.beam_broken, sm.beam_latched, (link.link_up if link else None), rescue,
                                int(time.time() * 1000))
        if st is not None:
            self._put(("status", st))
        return st

    def _put(self, item: tuple) -> None:
        while True:
            try:
                self._q.put_nowait(item)
                return
            except queue.Full:                    # 오래 연결이 안 된 경우: 가장 오래된 것을 버림
                try:
                    self._q.get_nowait()
                    self.dropped += 1
                except queue.Empty:
                    pass

    def close(self, timeout: float = 5.0) -> None:
        """큐에 남은 것을 보내 보고(연결돼 있으면) 연결을 끊는다."""
        self._closed = True
        try:
            self._q.put_nowait(None)
        except queue.Full:
            pass
        self._thread.join(timeout)
        if self._conn is not None and self.connected:
            try:
                self._conn.disconnect().result(timeout=timeout)
            except Exception:
                pass

    # ------------------------------------------------------------ 전송 스레드
    def _connect(self) -> None:
        from awscrt import mqtt                     # awsiotsdk 는 실제 전송할 때만 필요
        from awsiot import mqtt_connection_builder

        def interrupted(connection, error, **kw):
            self.connected = False
            self._log(f"연결 끊김: {error} (자동 재연결)")

        def resumed(connection, return_code, session_present, **kw):
            self.connected = True
            self._log("재연결됨")

        d = self.cert_dir
        self._conn = mqtt_connection_builder.mtls_from_path(
            endpoint=self.endpoint,
            cert_filepath=os.path.join(d, "device.cert.pem"),
            pri_key_filepath=os.path.join(d, "device.private.key"),
            ca_filepath=os.path.join(d, "AmazonRootCA1.pem"),
            client_id=self.thing,                   # 정책상 Thing 이름과 같아야 함
            clean_session=True,
            keep_alive_secs=30,
            on_connection_interrupted=interrupted,
            on_connection_resumed=resumed,
        )
        self._qos = mqtt.QoS.AT_LEAST_ONCE
        self._conn.connect().result(timeout=15)
        self.connected = True
        self._log(f"연결됨 {self.endpoint} as {self.thing}")

    def _run(self) -> None:
        backoff = 1.0
        while not self._closed:                     # 처음 연결: 될 때까지 재시도 (큐는 계속 쌓임)
            try:
                self._connect()
                break
            except Exception as e:
                self._log(f"연결 실패: {e} → {backoff:.0f}s 뒤 재시도")
                time.sleep(backoff)
                backoff = min(backoff * 2, 30.0)
        if self._conn is None or not self.connected:
            return
        while True:
            item = self._q.get()
            if item is None:
                break
            kind, body = item
            topic = self.topic if kind == "event" else self.status_topic
            fut, _ = self._conn.publish(topic=topic, payload=json.dumps(body, ensure_ascii=False), qos=self._qos)
            if kind == "event":
                fut.add_done_callback(lambda f, ev=body: self._done(f, ev))
            else:
                fut.add_done_callback(self._status_done)

    def _status_done(self, fut) -> None:
        if fut.exception() is None:
            self.status_sent += 1
        else:
            self._log(f"상태 전송 실패: {fut.exception()}")

    def _done(self, fut, ev: dict) -> None:
        if fut.exception() is None:
            self.sent += 1
            self._log(f"전송 {ev['prev']} → {ev['event']} ({ev['trigger']})")
        else:
            self._log(f"전송 실패 {ev['prev']} → {ev['event']}: {fut.exception()}")


# ---------------------------------------------------------------- 손으로 시험
DEMO = [   # (prev, state, reason, evidence) — 단계가 안 바뀌는 줄은 걸러져야 한다
    ("DOOR_OPEN", "MONITORING", "door:closed", {"door": "closed", "car": "stopped"}),
    ("MONITORING", "WARNING", "lean", {"door": "closed", "car": "stopped", "warning": ["lean"]}),   # 비전 단독
    ("WARNING", "MONITORING", "tick", {"door": "closed", "car": "stopped"}),
    ("MONITORING", "SLOW_OBSERVE", "beam", {"door": "closed", "car": "moving", "danger": ["beam"]}),
    ("SLOW_OBSERVE", "DANGER_MOVING", "beam,vision",
     {"door": "closed", "car": "moving", "danger": ["beam"], "vision_confirm": True, "pose_level": 3}),
    ("DANGER_MOVING", "DOOR_OPEN", "operator_reset", {"door": "open", "car": "stopped"}),
    ("DOOR_OPEN", "FAULT", "vision_timeout", {"door": "open", "car": "stopped", "faults": ["vision_timeout"]}),
    ("FAULT", "DOOR_OPEN", "pose:0", {"door": "open", "car": "stopped"}),
]

RIDE = [   # 대시보드 시험용 운행 한 번: (state, reason, door, car, 층, 빔 끊김, 빔 래치, rescue, pose_level)
    ("DOOR_OPEN", "start", "open", "stopped", 1, False, False, None, 0),
    ("MONITORING", "door:closed", "closed", "stopped", 1, False, False, None, 0),
    ("MONITORING", "car:moving", "closed", "moving", 1, False, False, None, 0),
    ("MONITORING", "car:moving", "closed", "moving", 2, False, False, None, 0),
    ("SLOW_OBSERVE", "beam", "closed", "moving", 2, True, True, None, 0),
    ("SLOW_OBSERVE", "beam", "closed", "moving", 3, True, True, None, 2),
    ("DANGER_MOVING", "beam,vision", "closed", "stopped", 3, True, True, None, 3),
    ("DANGER_MOVING", "rescue", "closed", "moving", 3, False, True, "start", 3),
    ("DANGER_MOVING", "rescue", "closed", "moving", 2, False, True, "start", 0),
    ("DANGER_MOVING", "rescue", "open", "stopped", 1, False, True, "done", 0),
    ("DOOR_OPEN", "operator_reset", "open", "stopped", 1, False, False, "done", 0),
]


def ride(cloud: Optional["CloudLink"], thing: str, gap: float, dry: bool) -> None:
    """RIDE 를 상태(status)와 이벤트(event)로 보낸다. dry 면 출력만."""
    from types import SimpleNamespace as NS
    tracker, prev = StatusTracker(), None
    for state, reason, door, car, fl, broken, latched, rescue, pose in RIDE:
        sm = NS(state=state, beam_latched=latched, inp=NS(door=door, car=car, beam_broken=broken))
        link = NS(snapshot={"fl": fl}, link_up=True)
        ev = None
        if prev is not None and state != prev:
            msg = StateChange(now(), prev, state, reason,
                              {"door": door, "car": car, "danger": ["beam"] if latched else [], "pose_level": pose})
            ev = cloud.on_message(msg, fl) if cloud else to_event(msg, time.time(), now(), thing, fl)
        st = (cloud.update_status(sm, link, rescue) if cloud else
              tracker.update(state, door, car, fl, broken, latched, True, rescue, int(time.time() * 1000)))
        print(f"{fl}층 {car:<8} {door:<7} {state:<13}" + (f"  이벤트 {ev['prev']} → {ev['event']}" if ev else "")
              + (f"  상태 dir={st['dir']}" if st else ""))
        if dry and st:
            print("   ", json.dumps(st, ensure_ascii=False))
        prev = state
        time.sleep(0 if dry else gap)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="AWS IoT Core 이벤트 전송 시험 (가짜 StateChange 순서를 보냄)")
    ap.add_argument("--endpoint", default=os.environ.get("AWS_IOT_ENDPOINT"))
    ap.add_argument("--thing", default=os.environ.get("AWS_IOT_THING", "elevator_pi_01"))
    ap.add_argument("--cert-dir", default=os.environ.get("AWS_IOT_CERT_DIR"))
    ap.add_argument("--floor", type=int, default=1, help="가짜 현재 층")
    ap.add_argument("--gap", type=float, default=2.0, help="가짜 상태 변화 사이 간격 (초)")
    ap.add_argument("--dry-run", action="store_true", help="네트워크 없이 보낼 내용만 출력")
    ap.add_argument("--ride", action="store_true", help="대시보드 시험: 운행 한 번을 상태+이벤트로 보냄")
    a = ap.parse_args(argv)

    cloud = None
    if not a.dry_run:
        if not a.endpoint:
            ap.error("--endpoint 또는 AWS_IOT_ENDPOINT 가 필요합니다 (--dry-run 이면 생략 가능)")
        cloud = CloudLink(a.endpoint, a.thing, a.cert_dir)
    try:
        if a.ride:
            ride(cloud, a.thing, a.gap, a.dry_run)
            return 0
        for prev, state, reason, ev in DEMO:
            msg = StateChange(now(), prev, state, reason, ev)
            out = (cloud.on_message(msg, a.floor) if cloud
                   else to_event(msg, time.time(), now(), a.thing, a.floor))
            print(f"{prev:>13} → {state:<13} {'보냄' if out else '안 보냄'}"
                  + (f"  {json.dumps(out, ensure_ascii=False)}" if out and a.dry_run else ""))
            time.sleep(0 if a.dry_run else a.gap)
    except KeyboardInterrupt:
        pass
    finally:
        if cloud:
            cloud.close()
            print(f"[cloud] 이벤트 {cloud.sent} · 상태 {cloud.status_sent} · 버림 {cloud.dropped}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
