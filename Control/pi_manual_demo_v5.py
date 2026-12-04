#!/usr/bin/env python3
"""ESP32 수동 조작 데모 — Control/PROTOCOL.md v0.2 (PROTO_VERSION 2).

키보드로 넣은 상태(normal / warning / danger)를 Pi 하트비트 JSON {"hb":n,"st":"..."} 에 실어 ESP32 로 보낸다.
시리얼 처리는 저장소의 door_control.esp32_bridge (Esp32Bridge + Esp32Link) 를 그대로 쓴다.

    python pi_manual_demo.py --port /dev/ttyUSB0          # 실제 ESP32
    python pi_manual_demo.py --fake                       # 하드웨어 없이 (가짜 ESP32)
    python pi_manual_demo.py --port /dev/ttyUSB0 --ai     # + AI 파이프라인 (replay). 'auto' 로 넘겨줌
    python pi_manual_demo.py --port /dev/ttyUSB0 --ai --beam-udp 5601
                                                          # + 빔 센서 (따로 실행: python Control/pi/door_control/beam_sensor.py)
                                                          #   broken 은 관리자 reset 때까지 상태 머신이 래치

명령 (help 로 다시 보기)
    normal | warning | danger   수동 모드로 바꾸고 st 를 보냄          {"hb":n,"st":"..."}
    floor <1~5>                 카가 지금 있는 층을 ESP32 에 알려 줌   {"cmd":"set_floor","fl":N}
    reset                       비상정지·고장·빔 래치 해제 (st=normal 후) {"cmd":"reset"}
    auto                        st 를 AI 상태 머신이 정함 (--ai 필요)
    arm                         replay 재무장 (--ai, 카가 움직이면 재생 시작)
    go <층>                     층 버튼 (--fake 만. 실제 ESP32 는 버튼으로 운행)
    quiet                       Pi 하트비트 멈춤/재개 (연결 끊김 시험)
    raw <json>                  JSON 한 줄을 그대로 보냄 (시험용)
    status | help | q
"""
from __future__ import annotations


import argparse
import json
import os
import queue
import sys
import threading
import time


def _find_root() -> str:
    """이 파일 위치에서 위로 올라가며 common/door_common 이 있는 저장소 루트를 찾는다 (어느 폴더에 둬도 동작)."""
    d = os.path.dirname(os.path.abspath(__file__))
    while True:
        if os.path.isdir(os.path.join(d, "common", "door_common")):
            return d
        parent = os.path.dirname(d)
        if parent == d:
            sys.exit("저장소 루트(common/door_common)를 찾지 못함: 이 파일을 Elevator-Safety-Vision-AI 안에 두세요")
        d = parent


ROOT = _find_root()
for _d in ("common", "Analysis", os.path.join("Control", "pi")):
    _p = os.path.join(ROOT, _d)
    if _p not in sys.path:
        sys.path.insert(0, _p)

from door_common.messages import ActionCommand, DeviceEvent, PoseFrame, StateChange, now  # noqa: E402
from door_control.esp32_bridge import Esp32Bridge  # noqa: E402

STATES = ("normal", "warning", "danger")
T0 = now()


def log(msg: str) -> None:
    print(f"[{now() - T0:7.2f}] {msg}", flush=True)


# ==================================================
# AI 파이프라인 (--ai 일 때만)
# ==================================================

class Replay:
    """녹화된 PoseFrame 을 실제 시간에 맞춰 다시 내보낸다."""

    def __init__(self, path: str, skip_s: float = 0.0):
        from door_common.transport import read_jsonl
        frames = [m for m in read_jsonl(path) if isinstance(m, PoseFrame)]
        if not frames:
            raise ValueError(f"PoseFrame 이 없음: {path}")
        t0 = frames[0].ts
        self.frames = [f for f in frames if f.ts - t0 >= skip_s]
        if not self.frames:
            raise ValueError("skip 뒤에 남은 프레임이 없음")
        self.base = self.frames[0].ts
        self.start = None
        self.i = 0

    def begin(self) -> None:
        self.start, self.i = now(), 0

    def stop(self) -> None:
        self.start = None

    @property
    def running(self) -> bool:
        return self.start is not None and self.i < len(self.frames)

    def due(self):
        out = []
        while self.running and self.frames[self.i].ts - self.base <= now() - self.start:
            f = self.frames[self.i]
            out.append(PoseFrame(ts=now(), frame_id=f.frame_id, persons=f.persons, infer_ms=f.infer_ms,
                                 source="replay", img_w=f.img_w, img_h=f.img_h))
            self.i += 1
        return out


class Ai:
    def __init__(self, a):
        from door_analysis.pipeline import AnalysisPipeline
        from door_common.door_geometry import DoorGeometry

        cfg = a.config if os.path.exists(a.config) else os.path.join(ROOT, "Vision", "config", "vision_cam03.json")
        with open(cfg, encoding="utf-8") as f:
            door = DoorGeometry.from_config(json.load(f))
        rules = {}
        if os.path.exists(a.rules):
            with open(a.rules, encoding="utf-8") as f:
                rules = json.load(f)
        self.pl = AnalysisPipeline(door, rules, door_state="closed", car_state="stopped", start_ts=now())
        self.replay = None
        self.sub = None
        self.beam_sub = None
        self.beam_value = None                           # 빔 센서의 마지막 값 (표시용)
        if a.beam_udp:
            from door_common.transport import UdpSubscriber
            self.beam_sub = UdpSubscriber(port=a.beam_udp) if a.beam_udp != a.udp else None
            log(f"AI: UDP {a.beam_udp} 에서 빔(DeviceEvent beam) 수신")
        self.armed = True
        self.fid = 0
        self.next_idle = now()
        if a.udp:
            from door_common.transport import UdpSubscriber
            self.sub = UdpSubscriber(port=a.udp)
            log(f"AI: UDP {a.udp} 에서 PoseFrame 수신")
        else:
            self.replay = Replay(a.replay, a.skip)
            log(f"AI: replay {len(self.replay.frames)} frames (카가 움직이면 재생)")

    @property
    def st(self) -> str:
        return self.pl.sm.esp32_state

    def route(self, outs) -> None:
        for m in outs:
            if isinstance(m, StateChange):
                log(f"AI STATE {m.prev} -> {m.state} ({m.reason})  => st={self.st}")
            elif isinstance(m, ActionCommand):
                log(f"AI ACTION {m.target} {m.action} {m.params or ''}")

    def on_device(self, ev: DeviceEvent) -> None:
        self.route(self.pl.handle(ev))
        if not self.replay:
            return
        if ev.kind == "car" and ev.value == "moving" and self.armed and not self.replay.running:
            self.armed = False
            self.replay.begin()
            log("REPLAY START")
        if ev.kind == "door" and ev.value == "open" and self.replay.running:
            self.replay.stop()
            log("REPLAY STOP (door open)")

    def on_beam(self, ev: DeviceEvent) -> None:
        """빔 센서 프로세스가 보낸 broken / unbroken. 같은 값이 주기적으로 다시 오므로 바뀔 때만 로그."""
        ev.ts = now()                                    # 받은 시각으로 다시 찍음 (보내는 쪽 시계와 무관)
        was = self.pl.sm.beam_latched
        if ev.value != self.beam_value:
            log(f"BEAM {ev.value}")
            self.beam_value = ev.value
        self.route(self.pl.handle(ev))
        if self.pl.sm.beam_latched and not was:
            log("BEAM LATCHED (관리자 reset 까지 유지)")

    def step(self) -> None:
        msgs = self.sub.poll() if self.sub else []
        if self.beam_sub:
            msgs += self.beam_sub.poll()
        for m in msgs:
            if isinstance(m, DeviceEvent) and m.kind == "beam":
                self.on_beam(m)
        if self.sub:
            frames = [m for m in msgs if isinstance(m, PoseFrame)]
            for f in frames:
                f.ts = now()
        elif self.replay and self.replay.running:
            frames = self.replay.due()
        elif now() >= self.next_idle:            # 재생이 없을 때도 '비전 살아 있음' 을 알림
            self.fid += 1
            frames = [PoseFrame(ts=now(), frame_id=self.fid, persons=[], source="idle")]
            self.next_idle = now() + 0.1
        else:
            frames = []
        for f in frames:
            self.route(self.pl.handle(f))
        self.route(self.pl.tick(now()))

# ==================================================
# Main
# ==================================================

def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="ESP32 수동 조작 데모 (PROTOCOL.md v0.2)")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--port", help="예: /dev/ttyUSB0")
    g.add_argument("--fake", action="store_true", help="가짜 ESP32 와 대화")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--ai", action="store_true", help="AI 파이프라인도 돌림 ('auto' 명령으로 st 를 넘김)")
    ap.add_argument("--mode", choices=("manual", "auto"), default="manual", help="시작 모드 (auto 는 --ai 필요)")
    ap.add_argument("--replay", default=os.path.join(ROOT, "Analysis", "data", "poses", "cam03_leash_drag.jsonl"))
    ap.add_argument("--skip", type=float, default=0.0)
    ap.add_argument("--udp", type=int, help="PoseFrame 수신 포트")
    ap.add_argument("--beam-udp", type=int, help="빔 DeviceEvent 수신 포트 (door_control.beam_sensor 의 --port)")
    ap.add_argument("--config", default=os.path.join(ROOT, "Vision", "config", "vision_cam03_leash_drag.json"))
    ap.add_argument("--rules", default=os.path.join(ROOT, "Analysis", "config", "rules.json"))
    ap.add_argument("-v", "--verbose", action="store_true", help="주고받는 모든 줄 (하트비트 포함)")
    a = ap.parse_args(argv)

    if a.mode == "auto" and not a.ai:
        ap.error("--mode auto 는 --ai 와 같이 써야 함")
    if a.beam_udp and not a.ai:
        ap.error("--beam-udp 는 --ai 와 같이 써야 함 (빔 판단은 상태 머신이 함)")

    br = Esp32Bridge(port=a.port, baud=a.baud, fake=a.fake, verbose=a.verbose)
    ai = Ai(a) if a.ai else None

    mode = a.mode
    manual_st = "normal"
    dev = {"door": None, "car": None, "rescue": None, "fault": None}
    last_fl = None
    n_log = 0

    cmds: "queue.Queue[str]" = queue.Queue()

    def stdin_reader():
        for ln in sys.stdin:
            cmds.put(ln.strip())
        cmds.put("q")

    threading.Thread(target=stdin_reader, daemon=True).start()

    def send_st(st: str, why: str) -> None:
        """st 가 바뀌면 바로 한 줄 보내고, 이후 200 ms 하트비트마다 같은 값을 계속 보낸다."""
        if st == br.link.st:
            return
        br.set_state(st)
        if br.link.hb_enabled:
            log(f'PI -> ESP32 {{"hb":{br.link.hb_seq},"st":"{st}"}}   ({why})')
        else:
            log(f"st={st} ({why}) — quiet 중: 하트비트를 다시 켜면 전송")

    def send_cmd(obj: dict) -> None:
        """조작 명령 한 줄 (PROTOCOL v0.2 확장). ack 없음: 결과는 ESP32 의 '#' 줄과 하트비트 fl 로 확인."""
        line = json.dumps(obj, separators=(",", ":"))
        br._write(line + "\n")
        log(f"PI -> ESP32 {line}")
        if a.fake:
            log("  (가짜 ESP32 는 cmd 를 모름: '# unknown line' 으로 무시됨)")

    print(__doc__.split("명령")[1].strip().split("\n", 1)[1], flush=True)
    log(f"MODE {mode}  st={br.link.st}  port={'fake' if a.fake else a.port}")

    try:
        while True:
            # ---------------- ESP32 → Pi
            for ev in br.poll():
                if ev.kind in dev:
                    dev[ev.kind] = None if (ev.kind == "fault" and ev.value == "clear") else ev.value
                log(f"ESP32 -> PI  {ev.kind}={ev.value}")
                if ai:
                    ai.on_device(ev)

            for _ts, msg in br.link.log[n_log:]:          # ESP32 의 '#' 디버그 줄, 링크 up/down 등
                log(f"  {msg}")
            n_log = len(br.link.log)

            if br.link.hello and "_shown" not in br.link.hello:
                h = br.link.hello
                log(f"ESP32 BOOT fw={h.get('fw')} proto={h.get('proto')}")
                h["_shown"] = True

            fl = br.link.snapshot.get("fl")
            if fl is not None and fl != last_fl:
                log(f"ESP32 floor = {fl}")
                last_fl = fl

            # ---------------- AI
            if ai:
                ai.step()

            # ---------------- Pi → ESP32 (st)
            if mode == "auto":
                send_st(ai.st, "auto")
            else:
                send_st(manual_st, "manual")

            # ---------------- 키보드
            while not cmds.empty():
                c = cmds.get().split(maxsplit=1)
                if not c:
                    continue
                cmd = c[0].lower()

                if cmd in ("q", "quit", "exit"):
                    raise KeyboardInterrupt

                elif cmd in STATES:
                    mode, manual_st = "manual", cmd
                    send_st(manual_st, "manual")

                elif cmd in ("floor", "set_floor"):
                    if len(c) < 2 or not c[1].isdigit() or not 1 <= int(c[1]) <= 5:
                        log("사용법: floor 3   (1~5, 카가 멈춰서 층 마커 위에 있을 때)")
                    else:
                        send_cmd({"cmd": "set_floor", "fl": int(c[1])})

                elif cmd == "reset":
                    # 1) st 를 danger 에서 내림 (프로토콜상 emergency_reset)
                    if ai:
                        ai.route(ai.pl.handle(DeviceEvent(now(), "operator", "reset")))
                    if mode == "manual":
                        manual_st = "normal"
                    send_st(ai.st if (ai and mode == "auto") else manual_st, "reset")
                    # 2) 래치·고장 해제 명령 (같은 시리얼 순서로 st=normal 뒤에 도착)
                    send_cmd({"cmd": "reset"})

                elif cmd == "auto":
                    if not ai:
                        log("auto 는 --ai 로 실행했을 때만")
                    else:
                        mode = "auto"
                        log(f"MODE auto (AI 상태 {ai.pl.state} => st={ai.st})")

                elif cmd == "arm":
                    if ai and ai.replay:
                        ai.armed = True
                        log("REPLAY ARMED")
                    else:
                        log("arm 은 --ai (replay) 일 때만")

                elif cmd == "go":
                    if not a.fake:
                        log("실제 ESP32 는 버튼으로 운행 (PROTOCOL 0장: 운행은 ESP32 가 결정)")
                    elif len(c) < 2 or not c[1].isdigit():
                        log("사용법: go 3")
                    else:
                        br.io.press_go(int(c[1]))

                elif cmd == "quiet":
                    br.link.hb_enabled = not br.link.hb_enabled
                    log(f"Pi 하트비트 {'재개' if br.link.hb_enabled else '멈춤 (ESP32 는 600 ms 뒤 출발 금지)'}")

                elif cmd == "raw":
                    if len(c) < 2:
                        log('사용법: raw {"hb":1,"st":"normal"}')
                    else:
                        br._write(c[1] + "\n")
                        log(f"PI -> ESP32 {c[1]}   (raw)")

                elif cmd == "status":
                    log(f"mode={mode} st={br.link.st} link={'up' if br.link.link_up else 'down'} "
                        f"hb_tx={'on' if br.link.hb_enabled else 'off'} fl={last_fl}"
                        + (f" ai={ai.pl.state}" if ai else ""))
                    log(f"esp32 {json.dumps(dev)}")
                    if ai:
                        log(f"beam now={ai.beam_value} latched={ai.pl.sm.beam_latched}")

                elif cmd == "help":
                    print(__doc__.split("명령")[1].strip().split("\n", 1)[1], flush=True)

                elif cmd == "reset_but":
                    dev["beam"] = "unbroken"
                    log("beam 상태를 unbroken으로 초기화")

                else:
                    log("알 수 없는 명령 (help)")

            time.sleep(0.02)

    except KeyboardInterrupt:
        pass
    finally:
        br.close()
        log("종료" + (f" (AI 상태 {ai.pl.state})" if ai else ""))


    return 0


if __name__ == "__main__":
    sys.exit(main())
