#!/usr/bin/env python3
"""[Pi에서 실행] 전체 파이프라인 end-to-end 시험 — 영상(가상 카메라) → 비전 → 해석 → ESP32(st) → 클라우드.

영상 한 편이 시험 한 번이다. 영상마다
  1) 비전 프로세스가 영상을 실시간으로 흘리며 포즈를 뽑는다 (처리가 늦으면 프레임을 버림 = 실제 카메라와 같음)
  2) 빔·문·카 이벤트가 들어온다 (빔: 시나리오 시각 또는 실제 GPIO, 문·카: 실제/가짜 ESP32 또는 시나리오)
  3) 해석(AnalysisPipeline)이 상태를 정하고 ESP32 로 st 를 보낸다, 클라우드로 이벤트를 보낸다
  4) 끝나면 관리자 리셋을 넣고 다음 영상
모든 입력·결정·송수신 시각을 기록해 단계별 시간, end-to-end 시간, 정확도를 낸다 (e2e_report.py).

장치 모드 (--esp32)
  none          ESP32 없이 시나리오의 문·카 이벤트를 해석에 바로 넣음 (해석 정확도만. run_video 와 같은 조건)
  fake          가짜 ESP32 (door_control.fake_esp32). 시나리오의 출발 시각에 자동 출발, st 에 따라 정지·복귀
  /dev/ttyUSB0  실제 ESP32 (new_elev 펌웨어). 출발은 --depart 로 (기본: 화면 안내에 맞춰 사람이 버튼)

빔 (--beam) — 빔 1개, broken/unbroken. 끊김은 상태 머신이 관리자 리셋까지 래치
  scenario      video_events.json 의 빔 시각. ESP32 가 있으면 '실제 출발 시각 + (빔 - 출발)' 로 맞춤
  gpio[:핀]     실제 브레이크빔. Control/pi/door_control/beam_sensor.py 를 띄워 UDP 로 받는다 (실제 시스템과 같은 경로)
  udp[:포트]    따로 띄운 beam_sensor.py 의 UDP 만 받는다 (기본 5601)

클라우드 (--cloud): none | dry (보낼 내용만 기록) | aws (AWS IoT Core, 전송 완료(PUBACK)까지 시간 측정)
클립 (--clip):      none | local (mp4 를 결과 폴더에 저장) | s3 (S3 업로드, 인코딩·업로드 시간 측정)

예)
  # 1. 해석 정확도 + 비전·해석 시간 (하드웨어 없이, 모든 영상)
  python e2e/run_e2e.py --esp32 none
  # 2. 가짜 ESP32 로 제어 루프까지
  python e2e/run_e2e.py --esp32 fake Vision/videos/leash Vision/videos/normal
  # 3. 실제 키트 + 실제 빔 + AWS (영상마다 안내에 맞춰 출발 버튼)
  python e2e/run_e2e.py --esp32 /dev/ttyUSB0 --floor 1 --beam gpio:26 --cloud aws --clip s3 Vision/videos/leash
결과: out/e2e/<시각>_<모드>/ (frames.csv, inputs.csv, events.csv, results.csv, report.md)
"""
from __future__ import annotations

import argparse
import csv
import heapq
import json
import multiprocessing as mp
import os
import queue
import sys
import threading
import time
from typing import Any, Dict, List, Optional

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ("common", "Vision", "Analysis", os.path.join("Control", "pi"), ""):
    if os.path.join(ROOT, _d) not in sys.path:
        sys.path.insert(0, os.path.join(ROOT, _d))

from door_common.door_geometry import DoorGeometry  # noqa: E402
from door_common.messages import DeviceEvent, PoseFrame, StateChange, now  # noqa: E402
from door_analysis.pipeline import AnalysisPipeline  # noqa: E402
from door_analysis.state import DANGER_MOVING, SLOW_OBSERVE  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from e2e_vision import pose_worker, vision_worker  # noqa: E402
from e2e_show import DemoLog  # noqa: E402
import e2e_sched  # noqa: E402

WAKE = threading.Event()        # --arch split: 입력이 들어오면 안전 루프를 바로 깨운다 (주기 폴링 대신)

EVENTS_JSON = os.path.join(ROOT, "Analysis", "config", "scenarios", "video_events.json")
RULES_JSON = os.path.join(ROOT, "Analysis", "config", "rules.json")
MIN_FLOOR = 1
FW_FLOORS = 3          # 펌웨어 MAX_FLOOR (new_elev__1.ino). select 버튼은 1→2→…→MAX→1 로 돈다. 바뀌면 --fw-floors


def far_floor(cur: int, top: int) -> int:
    """지금 층에서 더 멀리 갈 수 있는 끝 층 (이동 시간을 길게)."""
    return MIN_FLOOR if cur - MIN_FLOOR > top - cur else top


def log(msg: str) -> None:
    print(msg, flush=True)


# ====================================================================== 시나리오
def stem(p: str) -> str:
    return os.path.splitext(os.path.basename(p))[0]


def label_of(name: str) -> str:
    """정답: 끼임 영상(entrap·drag)은 danger 가 나야 하고, 정상 영상은 나면 안 된다."""
    return "entrap" if ("entrap" in name or "drag" in name) else "normal"


def category_of(name: str) -> str:
    for c in ("leash", "lift", "scarf", "cam03"):
        if name.startswith(c):
            return "leash" if c == "cam03" else c
    return "normal" if name.startswith("normal") else "other"


def build_scenario(name: str, table: dict, beam_noise: bool, trip_s: Optional[float] = None) -> dict:
    """video_events.json → {events:[[t,kind,value]], t_move, beams:[(t,name,dur)], door0, car0}."""
    raw = table.get(name, table["_default"])
    events, beams = [], []
    for e in raw:
        t, kind, value = float(e[0]), e[1], e[2]
        if kind == "beam":
            beams.append((t, value, float(e[3]) if len(e) > 3 else 0.1))
        else:
            events.append([t, kind, value])
    events.sort(key=lambda e: e[0])
    t_move = next((t for t, k, v in events if k == "car" and v == "moving"), None)
    noise = False
    if beam_noise and label_of(name) == "normal" and not beams:
        # 정상 영상 + 빔 노이즈: 문이 닫힌 뒤 출발, 0.3 초 뒤 빔이 한 번 끊김 → 비전이 확인하면 오탐
        if t_move is None:
            # 문이 1 초 이상 닫혀 있는 첫 구간에서 0.3 초 뒤 출발
            doors = [(t, v) for t, k, v in events if k == "door"]
            if not doors or doors[0][0] > 0:
                doors = [(0.0, "closed")] + doors
            for i, (t, v) in enumerate(doors):
                end = doors[i + 1][0] if i + 1 < len(doors) else float("inf")
                if v == "closed" and end - t >= 1.0:
                    t_move = round(t + 0.3, 2)
                    events = sorted(events + [[t_move, "car", "moving"]], key=lambda e: e[0])
                    break
        if t_move is not None:
            beams.append((t_move + 0.3, "beam", 0.1))
            noise = True
    # ESP32 없이(none) 돌릴 때: 카는 출발 trip_s 초 뒤 도착한다고 본다 (기본 1→3층 = 2개 층 × 2 s)
    if trip_s and t_move is not None and not any(k == "car" and v == "stopped" and t > t_move
                                                 for t, k, v in events):
        events = sorted(events + [[round(t_move + trip_s, 2), "car", "stopped"]], key=lambda e: e[0])
    # 시험 구간: 출발 뒤 영상에서 카가 서거나 문이 열리면 거기서 끝 (그 뒤 장면은 '이동 중' 과 맞지 않음)
    t_cut = None
    if t_move is not None:
        t_cut = next((t for t, k, v in events if t > t_move and
                      ((k == "car" and v == "stopped") or (k == "door" and v in ("open", "closing")))), None)
        if t_cut is not None:
            events = [e for e in events if e[0] < t_cut]
    door0 = next((v for t, k, v in events if k == "door" and t <= 0), "closed")
    car0 = next((v for t, k, v in events if k == "car" and t <= 0), "stopped")
    return {"events": events, "t_move": t_move, "beams": beams, "door0": door0, "car0": car0,
            "beam_noise": noise, "t_cut": t_cut}


def list_videos(paths: List[str]) -> List[str]:
    import glob
    out = []
    for p in paths:
        if os.path.isdir(p):
            out += sorted(glob.glob(os.path.join(p, "**", "*.mp4"), recursive=True))
        else:
            out += sorted(glob.glob(p)) or [p]
    return [v for v in out if os.sep + "raw" + os.sep not in v]


# ====================================================================== 기록
class Recorder:
    def __init__(self, out_dir: str):
        os.makedirs(out_dir, exist_ok=True)
        self.dir = out_dir
        self.files, self.writers = {}, {}

    def row(self, name: str, d: Dict[str, Any]) -> None:
        d = {k: (round(v, 3) if isinstance(v, float) else v) for k, v in d.items()}
        if name == "results":                          # 영상마다 칸이 달라서 모아 두고 통째로 다시 씀
            self.results = getattr(self, "results", []) + [d]
            keys = list(dict.fromkeys(k for r in self.results for k in r))
            with open(os.path.join(self.dir, "results.csv"), "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=keys)
                w.writeheader()
                w.writerows(self.results)
            return
        if name not in self.writers:
            f = open(os.path.join(self.dir, f"{name}.csv"), "w", newline="", encoding="utf-8")
            w = csv.DictWriter(f, fieldnames=list(d.keys()), extrasaction="ignore")
            w.writeheader()
            self.files[name], self.writers[name] = f, w
        self.writers[name].writerow(d)
        self.files[name].flush()

    def close(self) -> None:
        for f in self.files.values():
            f.close()


# ====================================================================== 장치: 빔 GPIO · 버튼
class BeamUdp:
    """빔 센서 프로세스(Control/pi/door_control/beam_sensor.py)의 UDP DeviceEvent(beam) 를 받는다.
    pin 을 주면 센서 프로세스를 직접 띄운다 (끝날 때 같이 끈다)."""

    def __init__(self, port: int, pin: Optional[int] = None, invert: bool = False):
        import subprocess
        from door_common.transport import UdpSubscriber
        self.sub = UdpSubscriber(port=port)
        self.proc = None
        if pin is not None:
            cmd = [sys.executable, os.path.join(ROOT, "Control", "pi", "door_control", "beam_sensor.py"),
                   "--pin", str(pin), "--port", str(port)] + (["--invert"] if invert else [])
            self.proc = subprocess.Popen(cmd)
            log(f"빔 센서: GPIO{pin} → UDP {port} ({'invert' if invert else 'value==1 → broken'})")
        else:
            log(f"빔 센서: UDP {port} 수신 (beam_sensor.py 를 따로 실행)")

    def start_wakeup(self) -> None:
        """[--arch split] 받는 스레드를 따로 두고, 빔 값이 오면 안전 루프를 바로 깨운다."""
        self._q: "queue.Queue[tuple]" = queue.Queue()

        def run():
            while True:
                for m in self.sub.poll(timeout=0.5):
                    if isinstance(m, DeviceEvent) and m.kind == "beam":
                        self._q.put((m.ts, now(), m.value))
                        WAKE.set()
        self._thread = threading.Thread(target=run, daemon=True)
        self._thread.start()

    def poll(self) -> List[tuple]:
        """[(센서 시각, 받은 시각, 'broken'|'unbroken')]. 센서는 0.5 s 마다 지금 값을 다시 보낸다."""
        if hasattr(self, "_q"):
            out = []
            while True:
                try:
                    out.append(self._q.get_nowait())
                except queue.Empty:
                    return out
        t = now()
        return [(m.ts, t, m.value) for m in self.sub.poll()
                if isinstance(m, DeviceEvent) and m.kind == "beam"]

    def current(self, timeout: float = 1.0, bridge=None) -> Optional[str]:
        end, last = now() + timeout, None
        while now() < end:
            if bridge:
                bridge.poll()
            for _, _, v in self.poll():
                last = v
            if last:
                return last
            time.sleep(0.02)
        return last

    def close(self) -> None:
        if self.proc:
            self.proc.terminate()


class Presser:
    """출발 버튼 누르기: select 를 k 번 (목표층 올리기, 꼭대기 다음 1) → execute. 펌웨어 디바운스 50 ms."""
    fw_floors = FW_FLOORS

    def press_to(self, target: int, cur: int, at: float) -> None:
        k = (target - cur) % self.fw_floors

        def run():
            start = at - k * 0.3 - 0.3
            while now() < start:
                time.sleep(0.002)
            for _ in range(k):
                self.pulse("select")
            while now() < at:
                time.sleep(0.001)
            self.pulse("execute")
        threading.Thread(target=run, daemon=True).start()

    def pulse(self, which: str) -> None:
        raise NotImplementedError


class GpioPresser(Presser):
    """Pi GPIO 로 키트 버튼(select GPIO35, execute GPIO34) 을 누른다. 3.3 V 출력 + GND 공통 배선 필요."""

    def __init__(self, select_pin: int, execute_pin: int):
        from gpiozero import DigitalOutputDevice
        self.out = {"select": DigitalOutputDevice(select_pin), "execute": DigitalOutputDevice(execute_pin)}

    def pulse(self, which: str) -> None:
        self.out[which].on()
        time.sleep(0.15)
        self.out[which].off()
        time.sleep(0.15)


class PipePresser(Presser):
    """펌웨어 시뮬레이터(e2e/fw_sim)의 버튼 입력 파이프."""

    def __init__(self, path: str):
        self.f = open(path, "w", buffering=1)

    def pulse(self, which: str) -> None:
        self.f.write(("35" if which == "select" else "34") + "\n")
        time.sleep(0.3)


# ====================================================================== 클라우드
class Cloud:
    """none / dry / aws. aws 는 CloudLink 에 전송 완료 시각(PUBACK) 기록을 덧붙인다."""

    def __init__(self, mode: str, thing: str, endpoint: Optional[str], cert_dir: Optional[str]):
        self.mode, self.thing = mode, thing
        self.link = None
        self._status = None                                   # dry 용 StatusTracker
        if mode == "aws":
            from door_control.cloud_link import CloudLink

            class TimedCloud(CloudLink):
                def __init__(s, *a, **kw):
                    s.acks: Dict[str, tuple] = {}
                    super().__init__(*a, **kw)

                def _done(s, fut, ev):
                    s.acks[ev["event_id"]] = (now(), fut.exception() is None)
                    super()._done(fut, ev)

            if not endpoint:
                raise SystemExit("--cloud aws 는 --aws-endpoint 또는 AWS_IOT_ENDPOINT 가 필요합니다")
            self.link = TimedCloud(endpoint, thing, cert_dir, verbose=False)

    def wait_connected(self, timeout: float = 20.0, bridge=None) -> bool:
        if not self.link:
            return True
        end = now() + timeout
        while now() < end and not self.link.connected:
            keepalive(bridge, 0.1)
        return self.link.connected

    def on_change(self, m: StateChange, floor) -> Optional[dict]:
        if self.mode == "none":
            return None
        if self.link:
            return self.link.on_message(m, floor)
        from door_control.cloud_link import to_event
        return to_event(m, time.time(), now(), self.thing, floor)

    def status(self, sm, link, rescue) -> Optional[dict]:
        """대시보드 상태 (바뀐 것만). aws 는 전송, dry 는 보낼 내용만 만든다."""
        if self.link:
            return self.link.update_status(sm, link, rescue)
        if self.mode != "dry":
            return None
        if self._status is None:
            from door_control.cloud_link import StatusTracker
            self._status = StatusTracker()
        i = sm.inp
        return self._status.update(sm.state, i.door, i.car, (link.snapshot.get("fl") if link else None),
                                   i.beam_broken, sm.beam_latched, (link.link_up if link else None), rescue,
                                   int(time.time() * 1000))

    def ack(self, event_id: str):
        return self.link.acks.get(event_id) if self.link else None

    def close(self) -> None:
        if self.link:
            self.link.close()


# ====================================================================== 한 영상 = 한 시험
class Trial:
    def __init__(self, a, video: str, cfg: dict, rules: dict, sc: dict, bridge, beams_gpio, presser,
                 cloud: Cloud, rec: Recorder, run_dir: str):
        self.a, self.video, self.name = a, video, stem(video)
        self.cfg, self.rules, self.sc = cfg, rules, sc
        self.pose_q = self.door_q = self.inq = None
        self.bridge, self.beams_gpio, self.presser = bridge, beams_gpio, presser
        self.cloud, self.rec, self.run_dir = cloud, rec, run_dir
        self.label = label_of(self.name)
        self.res: Dict[str, Any] = {"video": self.name, "category": category_of(self.name), "label": self.label,
                                    "esp32": a.esp32, "beam": a.beam, "beam_noise": int(sc["beam_noise"])}
        self.t0 = None
        self.pending: List[tuple] = []                 # (시각, 순번, kind, value, 출처)
        self.seq = 0
        self.max_state = None
        self.changes: List[dict] = []
        self.st_tx: List[tuple] = []                   # (시각, st)
        self.esp_rx: List[tuple] = []                  # (시각, kind, value)
        self.cloud_sent: List[dict] = []
        self.cloud_status: List[dict] = []                 # 대시보드 상태 (바뀔 때마다)
        self.clip_done: List[tuple] = []
        self.rescue: Optional[str] = None                 # 마지막 rescue 값 (대시보드 상태용)
        self.demo: Optional[DemoLog] = DemoLog(video, self.name) if a.show else None   # --show: 기록만 (영상은 끝난 뒤)
        self._show_track = None
        self.frames = 0
        self.t_departed = None
        self.vision_end = None
        self.beams_seen: List[float] = []              # 해석에 들어간 빔 끊김 시각
        self._next_idle, self._idle_id = 0.0, 0
        self._beam_last = None
        self._beam_prev_row = None
        self._clip_q = None

    # ---------------------------------------------------------------- 보조
    def rel(self, t: Optional[float]) -> Optional[float]:
        return None if t is None or self.t0 is None else t - self.t0

    def schedule(self, t: float, kind: str, value: str, src: str) -> None:
        self.seq += 1
        heapq.heappush(self.pending, (t, self.seq, kind, value, src))

    def event(self, t: float, kind: str, detail: str, **kw) -> None:
        self.rec.row("events", {"video": self.name, "t": self.rel(t), "kind": kind, "detail": detail,
                                **{k: kw.get(k, "") for k in ("ms", "extra")}})
        if self.demo is not None:
            if kind == "state":                                 # 자막에 판단 근거를 붙인다 (reason=beam,vision ...)
                ex = str(kw.get("extra", ""))
                detail = detail + "|" + (ex.split("reason=", 1)[1].split(" ")[0] if "reason=" in ex else "")
            self.demo.event(t, kind, detail)

    def _show_state(self) -> None:
        """--show: 데모 영상에 쓸 상태 (바뀐 것만 기록). 층·방향은 대시보드와 같은 방식(StatusTracker)으로 낸다."""
        if self._show_track is None:
            from door_control.cloud_link import StatusTracker
            self._show_track = StatusTracker()
        sm, link = self.pl.sm, (self.bridge.link if self.bridge else None)
        i = sm.inp
        fl = link.snapshot.get("fl") if link else None
        self._show_track.update(sm.state, i.door, i.car, fl, i.beam_broken, sm.beam_latched,
                                link.link_up if link else None, self.rescue, 0)
        self.demo.state(now(), {"state": sm.state, "door": i.door, "car": i.car, "floor": fl,
                                "dir": self._show_track._dir, "beam": bool(i.beam_broken),
                                "latched": bool(sm.beam_latched), "rescue": self.rescue, "st": sm.esp32_state})

    # ---------------------------------------------------------------- 실행
    def run(self) -> Dict[str, Any]:
        a, sc = self.a, self.sc
        ctx = mp.get_context("spawn")
        out_q, ctrl_q = ctx.Queue(), ctx.Queue()
        clip = None
        if a.clip != "none":
            clip = {"mode": a.clip, "out_dir": os.path.join(self.run_dir, "clips"), "bucket": a.clip_bucket,
                    "cred_endpoint": a.clip_cred_endpoint, "thing": a.thing, "cert_dir": a.cert_dir}
            os.makedirs(clip["out_dir"], exist_ok=True)
        split = a.arch == "split"
        vcpus = sorted(range(e2e_sched.N_CPU)) if a.vision_cpus == "all" else sorted(e2e_sched.cpus_vision())
        vis_sched = {"cpus": vcpus, "other": True} if a.arch != "mono" else None
        threads = a.threads or (len(vcpus) if a.arch != "mono" else 0)
        self.pose_q = ctx.Queue() if split else None
        self.door_q = ctx.Queue() if split else None
        proc = ctx.Process(target=vision_worker, args=(self.video, self.cfg, out_q, ctrl_q, threads, 5, clip,
                                                       vis_sched, self.pose_q), daemon=True)
        proc.start()
        pproc = None
        # 자세 해석 프로세스: 비전이 1~3 이면 코어 0 을 쓰고, 비전이 전부(--vision-cpus all)면 전부를 쓴다.
        # 우선순위는 --pose-fifo (기본 40: 안전 루프 50·ESP32 49·빔 48 보다 낮고 비전보다 높음).
        # 보통 우선순위로 두면 onnxruntime 스레드 4개와 CPU 를 나눠 써서 자세 해석이 수십 ms 밀린다 (Pi 실측 최대 79 ms).
        pose_cpus = sorted(e2e_sched.cpus_safety()) if a.vision_cpus != "all" else vcpus
        pose_sched = {"cpus": pose_cpus, "fifo": a.pose_fifo} if a.pose_fifo > 0 else {"cpus": pose_cpus, "other": True}
        if split:
            pproc = ctx.Process(target=pose_worker, args=(self.cfg, self.rules, self.pose_q, self.door_q, out_q,
                                                          self.sc["door0"],
                                                          pose_sched),
                                daemon=True)
            pproc.start()
        self._clip_q = ctrl_q
        info = self._wait_ready(out_q, proc, need={"ready", "pose_ready"} if split else {"ready"})
        if info is None:
            return self.res
        self.res.update({"model": info["model"], "threads": info["threads"], "video_fps": round(info["fps"], 1),
                         "duration_s": round(info["duration"], 2), "arch": a.arch,
                         "sched_vision": info.get("sched", "-"), "sched_pose": info.get("pose_sched", "")})
        # 입력 큐: split 이면 별도 스레드가 받아서 바로 안전 루프를 깨운다
        self.inq = out_q
        self._fwd_stop = False
        if split:
            self.inq = queue.Queue()

            def forward():
                while not self._fwd_stop:
                    try:
                        m = out_q.get(timeout=0.05)
                    except queue.Empty:
                        continue
                    self.inq.put(m)
                    WAKE.set()
            threading.Thread(target=forward, daemon=True).start()

        # 시작 상태. 문은 출발 전까지 영상(시나리오) 기준: 키트의 문은 영상 속 문과 따로 움직이므로,
        # 출발 전에는 시나리오의 문 이벤트를, 출발 뒤에는 ESP32 의 문 이벤트를 해석에 넣는다.
        door0 = sc["door0"]
        self._door_sent = door0
        car0 = (self.bridge.link.car or "stopped") if self.bridge else sc["car0"]
        self.t0 = now() + (2.0 if self.presser else 0.5)      # 버튼으로 출발하면 목표층 고르는 시간만큼 앞당겨 둠
        self.pl = AnalysisPipeline(self.door, self.rules, door_state=door0, car_state=car0, start_ts=self.t0)
        ctrl_q.put(("start", self.t0))
        if self.demo is not None:
            self.demo.start(self.t0)

        # 시나리오 일정
        if not self.bridge:
            for t, kind, value in sc["events"]:
                if t > 0:
                    self.schedule(self.t0 + t, kind, value, "scenario")
            if a.beam == "scenario":
                for t, b, dur in sc["beams"]:
                    self.schedule(self.t0 + t, "beam", "broken", "scenario")
                    self.schedule(self.t0 + t + dur, "beam", "unbroken", "scenario")
        else:
            for t, kind, value in sc["events"]:
                if kind == "door" and 0 < t and (sc["t_move"] is None or t < sc["t_move"]):
                    self.schedule(self.t0 + t, kind, value, "scenario")
            if sc["t_move"] is not None:
                self._plan_departure()
        self.res["t_move_plan"] = sc["t_move"]
        if sc["t_cut"] is not None:
            self.schedule(self.t0 + sc["t_cut"], "_cut", "", "plan")
            self.res["t_cut"] = sc["t_cut"]

        tail_end = None
        try:
            while True:
                t = now()
                self._step(self.inq, ctrl_q)
                if self.vision_end is not None and tail_end is None:
                    tail_end = self.vision_end + self._tail()
                if tail_end is not None and t >= tail_end and not self._busy():
                    break
                if tail_end is not None and t >= tail_end + a.max_tail:
                    self.event(t, "note", "tail_timeout")
                    break
                self._sleep()
        finally:
            # 관리자 리셋을 상태 머신에도 넣는다: DANGER_MOVING 해제가 클라우드에 danger → normal (emergency_reset) 로 나간다
            t_r = now()
            self._outputs(self.pl.handle(DeviceEvent(t_r, "operator", "reset")), t_r, "device",
                          DeviceEvent(t_r, "operator", "reset"), now())
            ctrl_q.put(("stop",))
            end = now() + (90 if a.clip != "none" else 5)
            while proc.is_alive() and now() < end:        # 클립 마무리 (인코딩·업로드) 기다림
                self._drain(self.inq, ctrl_q, handle=False)
                keepalive(self.bridge, 0.05)                # 기다리는 동안에도 하트비트 (끊기면 ESP32 가 출발을 막음)
            self._drain(self.inq, ctrl_q, handle=False)
            proc.join(1)
            if proc.is_alive():
                proc.terminate()
            if pproc:
                self.pose_q.put(None)
                pproc.join(2)
                if pproc.is_alive():
                    pproc.terminate()
            self._fwd_stop = True
            if self.demo is not None:
                self.demo.save(os.path.join(self.run_dir, "demo"), now())
        self._finish()
        return self.res

    def _wait_ready(self, out_q, proc, need=frozenset({"ready"})):
        end = now() + 120
        need, info = set(need), None
        while True:
            try:
                msg = out_q.get(timeout=0.05)
            except queue.Empty:
                if self.bridge:                                 # 모델을 읽는 동안에도 하트비트 유지
                    self.bridge.poll()
                    esp_log(self.bridge)
                if now() > end:
                    self.res["error"] = "vision_not_ready"
                    return None
                continue
            if msg[0] == "ready":
                self.door = DoorGeometry.from_config(self.cfg)
                info = {**(info or {}), **msg[1]}
            elif msg[0] == "pose_ready":
                info = {**(info or {}), "pose_sched": msg[1]}
            if msg[0] in need:
                need.discard(msg[0])
                if not need:
                    return info
            if msg[0] == "error":
                log(msg[1])
                self.res["error"] = "vision_error"
                return None

    def _sleep(self) -> None:
        """mono·sched: 정해진 주기(--loop-ms)로 폴링. split: 입력이 오면 바로 깨고, 아니면 다음 예정 시각·최대 10 ms 까지."""
        if self.a.arch != "split":
            time.sleep(self.a.loop_ms / 1000.0)
            return
        wait = self.a.loop_ms / 1000.0
        if self.pending:
            wait = min(wait, max(0.0, self.pending[0][0] - now()))
        WAKE.wait(timeout=wait)
        WAKE.clear()

    def _tail(self) -> float:
        if self.max_state == DANGER_MOVING and self.bridge:
            return self.a.tail_s + 6.0                    # 출발층 복귀를 끝까지 본다
        return self.a.tail_s

    def _busy(self) -> bool:
        """복귀 중이면 끝내지 않는다 (rescue done/failed 까지)."""
        if not self.bridge or self.max_state != DANGER_MOVING:
            return False
        vals = [v for _, k, v in self.esp_rx if k == "rescue"]
        return not ("done" in vals or "failed" in vals)

    def _plan_departure(self) -> None:
        a, sc = self.a, self.sc
        t_dep = self.t0 + sc["t_move"]
        cur = self.bridge.link.snapshot.get("fl") or self.bridge_floor()
        target = a.target_floor or far_floor(cur, a.top_floor)
        self.res.update({"floor_from": cur, "floor_to": target})
        if a.esp32 == "fake":
            self.schedule(t_dep, "_depart", str(target), "plan")
        elif self.presser:
            self.presser.press_to(target, cur, t_dep)
        else:
            for k in (3, 2, 1, 0):
                self.schedule(t_dep - k, "_prompt", str(k), "plan")
        self.dep_target = target

    def bridge_floor(self) -> int:
        return getattr(self.bridge.io, "fake", None).floor if self.a.esp32 == "fake" else 1

    # ---------------------------------------------------------------- 한 바퀴
    def _step(self, out_q, ctrl_q) -> None:
        inputs = []                                         # (물리 시각, 종류, 메시지, 부가)
        t = now()
        while self.pending and self.pending[0][0] <= t:
            ts, _, kind, value, src = heapq.heappop(self.pending)
            if kind == "_depart":
                self.bridge.io.press_go(int(value))
                self.event(ts, "depart_cmd", f"go {value}")
                continue
            if kind == "_cut":
                self._clip_q.put(("cut",))
                continue
            if kind == "_prompt":
                log(f"  ▶ [{self.name}] 출발(execute) 버튼 " + ("지금!" if value == "0" else f"{value}…"))
                continue
            inputs.append((ts, "device", DeviceEvent(ts, kind, value), src))
        if self.beams_gpio:
            for sensor_ts, recv_ts, value in self.beams_gpio.poll():
                # 해석에는 받은 시각으로 넣고(실제 시스템과 같음), 지연은 센서가 값을 확정한 시각부터 잰다
                inputs.append((sensor_ts, "device", DeviceEvent(recv_ts, "beam", value), "beam_sensor"))
        if self.bridge:
            evs = self.bridge.poll()
            esp_log(self.bridge)
            for ev in evs:
                if not (ev.kind == "door" and self.t_departed is None):   # 출발 전 문은 시나리오 기준
                    inputs.append((ev.ts, "device", ev, "esp32"))
                if ev.kind in ("car", "door", "rescue", "fault"):
                    self.esp_rx.append((ev.ts, ev.kind, ev.value))
                    self.event(ev.ts, "esp32_rx", f"{ev.kind}={ev.value}")
                if ev.kind == "rescue":
                    self.rescue = ev.value
                if ev.kind == "car" and ev.value == "moving" and self.t_departed is None \
                        and self.sc["t_move"] is not None and ev.ts >= self.t0:
                    self._on_departed(ev.ts)
        inputs += self._drain(out_q, ctrl_q)
        if self.vision_end is not None and t >= self._next_idle:
            # 영상이 끝나도 카메라는 살아 있다: 사람 없는 프레임을 10 Hz 로 넣어 비전 타임아웃(FAULT)을 막음
            self._next_idle = t + 0.1
            self._idle_id += 1
            inputs.append((t, "idle", PoseFrame(ts=t, frame_id=-self._idle_id, persons=[], source="idle"), None))
        inputs.sort(key=lambda x: x[0])
        for phys, typ, msg, extra in inputs:
            if typ == "device" and msg.kind == "beam" and msg.value in ("broken", "blocked") \
                    and not (self.beams_seen and self._beam_last == "broken"):
                self.beams_seen.append(phys)                    # 끊김으로 바뀐 순간 (재전송은 빼고)
            if typ == "device" and msg.kind == "beam":
                self._beam_last = "broken" if msg.value in ("broken", "blocked") else "unbroken"
            t_h0 = now()
            if typ == "frame" and "pose_res" in extra:          # split: 자세 해석은 이미 끝남 → 상태 머신만
                outs = self.pl.sm.on_pose(msg.ts, *extra["pose_res"], msg.status)
            else:
                outs = self.pl.handle(msg)
            t_h1 = now()
            if self.door_q is not None and self.pl.sm.inp.door != self._door_sent:   # split: 문 상태를 자세 해석에 알림
                self._door_sent = self.pl.sm.inp.door
                self.door_q.put(self._door_sent)
            if typ == "idle":
                pass
            elif typ == "frame":
                tm = extra
                lvl = tm["pose_res"][0] if "pose_res" in tm else (self.pl.last.level if self.pl.last else 0)
                self.frames += 1
                if self.demo is not None:
                    self.demo.pose(msg, lvl)
                self.rec.row("frames", {
                    "video": self.name, "frame": msg.frame_id, "t_cap": self.rel(tm["t_cap"]),
                    "skipped": tm["skipped"], "persons": len(msg.persons), "level": lvl,
                    "wait_ms": tm["wait_ms"], "decode_ms": tm["decode_ms"], "resize_ms": tm["resize_ms"],
                    "pre_ms": tm["pre_ms"], "infer_ms": tm["infer_ms"], "post_ms": tm["post_ms"],
                    "track_ms": tm["track_ms"], "pet_ms": tm["pet_ms"], "msg_ms": tm["msg_ms"],
                    "vision_ms": tm["vision_ms"], "ipc_ms": (tm["t_deq"] - tm["t_sent"]) * 1e3,
                    "queue_ms": (t_h0 - tm["t_deq"]) * 1e3, "analysis_ms": (t_h1 - t_h0) * 1e3,
                    "hop_ms": tm.get("hop_ms", ""), "pose_ms": tm.get("pose_ms", ""),
                    "cap_to_decision_ms": (t_h1 - tm["t_cap"]) * 1e3})
            elif phys < self.t0:
                pass                                             # 시험 시작 전에 쌓여 있던 센서 값 (지연 통계에서 뺌)
            elif not (msg.kind == "beam" and extra == "beam_sensor" and msg.value == self._beam_prev_row):
                if msg.kind == "beam":
                    self._beam_prev_row = msg.value
                self.rec.row("inputs", {"video": self.name, "t": self.rel(phys), "kind": msg.kind,
                                        "value": msg.value, "src": extra,
                                        "poll_ms": (t_h0 - phys) * 1e3, "analysis_ms": (t_h1 - t_h0) * 1e3})
                if msg.kind != "car" or msg.value != "moving" or extra != "esp32":
                    self.event(phys, "input", f"{msg.kind}={msg.value}", extra=extra)
            self._outputs(outs, phys, typ, msg, t_h1)
        t_tick = now()
        self._outputs(self.pl.tick(t_tick), t_tick, "tick", None, now())
        self._send_state()
        if self.demo is not None:
            self._show_state()
        st = self.cloud.status(self.pl.sm, self.bridge.link if self.bridge else None, self.rescue)
        if st is not None:
            self.cloud_status.append(st)
            self.event(t_tick, "cloud_status",
                       f"{st['state']} fl={st['floor']} dir={st['dir']} door={st['door']} car={st['car']} "
                       f"beam={int(st['beam']['broken'])}/{int(st['beam']['latched'])} rescue={st['rescue']} "
                       f"lock={int(st['reset_lock'])}")

    def _on_departed(self, ts: float) -> None:
        self.t_departed = ts
        offset = ts - (self.t0 + self.sc["t_move"])
        self.res["depart_offset_s"] = round(offset, 3)
        self.event(ts, "departed", f"offset={offset:+.3f}s")
        if self.a.beam == "scenario":
            for t, b, dur in self.sc["beams"]:
                when = ts + (t - self.sc["t_move"])
                self.schedule(when, "beam", "broken", "scenario")
                self.schedule(when + dur, "beam", "unbroken", "scenario")

    def _drain(self, out_q, ctrl_q, handle: bool = True) -> list:
        inputs = []
        while True:
            try:
                msg = out_q.get_nowait()
            except queue.Empty:
                return inputs
            t = now()
            if msg[0] == "frame":
                pf, tm = msg[1], msg[2]
                tm["t_deq"] = t
                if handle:
                    inputs.append((tm["t_cap"], "frame", pf, tm))
            elif msg[0] == "end":
                self.vision_end = msg[1]["t_end"]
                self.res.update({"frames_processed": msg[1]["processed"], "frames_dropped": msg[1]["dropped"]})
                self.event(msg[1]["t_end"], "vision_end", f"processed={msg[1]['processed']}")
            elif msg[0] == "clip_done":
                _, key, result, enc, up, td = msg
                self.clip_done.append((td, key, result, enc, up))
                self.event(td, "clip_done", f"{result}", extra=f"encode={enc} upload={up}")
            elif msg[0] == "error":
                log(msg[1])
                self.res["error"] = "vision_error"
                self.vision_end = t

    def _outputs(self, outs, phys, typ, msg, t_dec) -> None:
        for m in outs:
            if not isinstance(m, StateChange):
                continue
            cause = typ if typ in ("frame", "idle") else (f"{msg.kind}={msg.value}" if msg is not None else "tick")
            ch = {"t": t_dec, "prev": m.prev, "state": m.state, "reason": m.reason, "cause": cause,
                  "cause_t": phys, "decision_ms": (t_dec - phys) * 1e3}
            self.changes.append(ch)
            order = [None, "DOOR_OPEN", "MONITORING", "FAULT", "WARNING", SLOW_OBSERVE, DANGER_MOVING]
            if order.index(m.state if m.state in order else None) > order.index(self.max_state):
                self.max_state = m.state
            self.event(t_dec, "state", f"{m.prev}->{m.state}", ms=ch["decision_ms"],
                       extra=f"reason={m.reason} cause={cause}")
            log(f"  {self.rel(t_dec):6.2f}s  {m.prev} → {m.state}  ({m.reason}; cause={cause}, "
                f"{ch['decision_ms']:.0f} ms)")
            fl = self.bridge.link.snapshot.get("fl") if self.bridge else None
            t_c = now()
            ev = self.cloud.on_change(m, fl)
            if ev is not None:
                self.cloud_sent.append({"t": t_c, "event": ev["event"], "event_id": ev["event_id"],
                                        "enqueue_ms": (now() - t_c) * 1e3})
                self.event(t_c, "cloud", f"{ev['prev']}->{ev['event']}", extra=ev["event_id"])
                if "clip_key" in ev and self.a.clip != "none":
                    self._clip_q.put(("clip", ev["clip_key"], m.ts))
            elif self.a.clip != "none" and m.state == DANGER_MOVING:
                from door_control.cloud_link import clip_key
                eid = f"{self.a.thing}-{int(time.time() * 1000)}"
                self._clip_q.put(("clip", clip_key(self.a.thing, eid, int(time.time() * 1000)), m.ts))

    def _send_state(self) -> None:
        if not self.bridge:
            st = self.pl.sm.esp32_state
            if not self.st_tx or self.st_tx[-1][1] != st:
                self.st_tx.append((now(), st))
            return
        st = self.pl.sm.esp32_state
        if st != self.bridge.link.st:
            t = now()                                       # 쓰기 직전 (응답이 쓰기 반환보다 먼저 올 수 있음)
            self.bridge.set_state(st)
            self.st_tx.append((t, st))
            last = self.changes[-1] if self.changes else None
            self.event(t, "st_tx", st, ms=(t - last["t"]) * 1e3 if last else "",
                       extra=f"write={(now() - t) * 1e3:.2f}ms")

    # ---------------------------------------------------------------- 결과
    def _finish(self) -> None:
        r, sc = self.res, self.sc
        r["frames_analyzed"] = self.frames
        r["max_state"] = self.max_state
        got_danger = any(c["state"] == DANGER_MOVING for c in self.changes)
        got_slow = any(c["state"] == SLOW_OBSERVE for c in self.changes)
        exp = self.label == "entrap"
        if sc["t_move"] is None and self.bridge:
            r["note"] = "no_departure_in_scenario"
        r["expected"] = "danger" if exp else "no_danger"
        r["danger"] = int(got_danger)
        r["slow"] = int(got_slow)
        r["outcome"] = ("TP" if got_danger else "FN") if exp else ("FP" if got_danger else "TN")
        if self.bridge and sc["t_move"] is not None and self.t_departed is None:
            r["note"] = "not_departed"
        first_beam = self.beams_seen[0] if self.beams_seen else None
        r["t_beam"] = self.rel(first_beam)
        slow = next((c for c in self.changes if c["state"] == SLOW_OBSERVE), None)
        dang = next((c for c in self.changes if c["state"] == DANGER_MOVING), None)
        if slow:
            r["t_slow"] = self.rel(slow["t"])
            r["slow_decision_ms"] = round(slow["decision_ms"], 1)
            tx = next((t for t, st in self.st_tx if st == "warning" and t >= slow["t"]), None)
            if tx is not None and slow["cause"].startswith("beam"):
                r["beam_to_st_ms"] = round((tx - slow["cause_t"]) * 1e3, 2)     # 빔 끊김 → st=warning 시리얼 쓰기
        if dang:
            r["t_danger"] = self.rel(dang["t"])
            r["danger_cause"] = "beam" if dang["cause"].startswith("beam") else dang["cause"]
            r["danger_decision_ms"] = round(dang["decision_ms"], 1)
            if first_beam is not None:
                r["detect_delay_s"] = round(dang["t"] - first_beam, 3)
            tx = next((t for t, st in self.st_tx if st == "danger" and t >= dang["t"]), None)
            if tx is not None and self.bridge:
                r["st_tx_ms"] = round((tx - dang["t"]) * 1e3, 2)
                stop = next((t for t, k, v in self.esp_rx if k == "car" and v == "stopped" and t >= tx), None)
                rs = next((t for t, k, v in self.esp_rx if k == "rescue" and v == "start" and t >= tx), None)
                rd = next(((t, v) for t, k, v in self.esp_rx if k == "rescue" and v in ("done", "failed")
                           and t >= tx), None)
                dop = next((t for t, k, v in self.esp_rx if k == "door" and v == "open" and t >= tx), None)
                if stop is not None:
                    r["esp_stop_rtt_ms"] = round((stop - tx) * 1e3, 1)
                    r["e2e_stop_ms"] = round((stop - dang["cause_t"]) * 1e3, 1)
                if rs is not None:
                    r["rescue_start_ms"] = round((rs - tx) * 1e3, 1)
                if rd is not None:
                    r["rescue_result"] = rd[1]
                    r["rescue_s"] = round(rd[0] - tx, 2)
                if dop is not None:
                    r["door_open_s"] = round(dop - tx, 2)
                fault = [v for t, k, v in self.esp_rx if k == "fault" and t >= tx and v != "clear"]
                if fault:
                    r["esp_fault"] = fault[0]
            ce = next((c for c in self.cloud_sent if c["event"] == "danger"), None)
            if ce is not None:
                r["cloud_enqueue_ms"] = round(ce["enqueue_ms"], 3)
                ack = self.cloud.ack(ce["event_id"])
                if ack:
                    r["cloud_ack_ms"] = round((ack[0] - ce["t"]) * 1e3, 1)
                    r["cloud_e2e_ms"] = round((ack[0] - dang["cause_t"]) * 1e3, 1)
                    r["cloud_ok"] = int(ack[1])
            if self.clip_done:
                td, key, result, enc, up = self.clip_done[0]
                r["clip_result"] = "ok" if result in ("uploaded",) or str(result).endswith(".mp4") else result
                r["clip_encode_s"] = round(enc, 2) if enc else ""
                r["clip_upload_s"] = round(up, 2) if up else ""
                r["clip_ready_s"] = round(td - dang["t"], 2)
        # 정상 이동이 danger 전에 끝났으면 (도착) 표시: 이동 시간이 짧으면 FN 의 원인
        if exp and not got_danger and self.bridge:
            arrived = next((t for t, k, v in self.esp_rx if k == "car" and v == "stopped"
                            and self.t_departed and t > self.t_departed), None)
            if arrived is not None:
                r["note"] = f"arrived_at_{self.rel(arrived):.2f}s_before_confirm"
        if sc["beams"] and not self.beams_seen:
            r["note"] = (r.get("note", "") + " beam_not_reached").strip()   # 영상이 출발·빔 전에 끝남
        if self.a.beam_noise and self.label == "normal" and not self.beams_seen and not got_danger:
            r["outcome"] = "NA"                            # 빔 노이즈를 넣을 수 없었던 정상 영상 (문이 계속 열림 등)
            r["note"] = (r.get("note", "") + " no_beam_noise_window").strip()
        r["vision_warn_s"] = round(self._warning_seconds(), 2)
        r["cloud_events"] = ",".join(c["event"] for c in self.cloud_sent)
        r["cloud_status_n"] = len(self.cloud_status)
        self.rec.row("results", r)

    def _warning_seconds(self) -> float:
        """비전 단독 WARNING 으로 있었던 시간 (정상 영상의 비전 오경보 정도)."""
        total, since = 0.0, None
        for c in self.changes:
            if c["state"] == "WARNING" and since is None:
                since = c["t"]
            elif c["state"] != "WARNING" and since is not None:
                total += c["t"] - since
                since = None
        if since is not None:
            total += (self.vision_end or now()) - since
        return total


# ====================================================================== ESP32 하트비트 유지 · 로그
_esp_log_n = 0


def esp_log(bridge) -> List[str]:
    """ESP32 가 보낸 '#' 디버그 줄(출발 막힘 이유·목표층 등)을 화면에 찍고 돌려준다."""
    global _esp_log_n
    if not bridge:
        return []
    new = [m for _, m in bridge.link.log[_esp_log_n:]]
    _esp_log_n = len(bridge.link.log)
    for m in new:
        if m.startswith("#") or "link" in m:
            log(f"    esp32 {m}")
    return new


def keepalive(bridge, seconds: float) -> None:
    """기다리는 동안에도 Pi 하트비트를 보낸다 (600 ms 끊기면 ESP32 가 출발을 막음: departure blocked: no_pi)."""
    end = now() + seconds
    while now() < end:
        if bridge:
            bridge.poll()
            esp_log(bridge)
        time.sleep(0.02)


# ====================================================================== 시험 사이: 리셋·대기
def operator_reset(bridge, a) -> None:
    """관리자 리셋: st=normal (펌웨어는 복귀가 끝나면 es 해제) + 고장이면 {"cmd":"reset"}."""
    bridge.set_state("normal")
    if a.esp32 not in ("none", "fake"):
        # 펌웨어는 이동·복귀 중에는 reset 을 거절한다 (reset rejected: moving) → 카가 선 뒤에 보낸다
        end = now() + 20
        while now() < end and bridge.link.car != "stopped":
            keepalive(bridge, 0.05)
        keepalive(bridge, 0.2)
        bridge._write(json.dumps({"cmd": "reset"}, separators=(",", ":")) + "\n")


def preselect_target(bridge, a) -> None:
    """사람이 출발할 때: 목표층(select)은 영상 전에 미리 맞춰 두고, '지금!' 에는 출발(execute)만 누르게 한다.
    펌웨어는 목표층 == 현재층이면 출발 대신 문을 연다. 리셋({"cmd":"reset"})은 목표층을 현재층으로 되돌린다."""
    cur = bridge.link.snapshot.get("fl") or 1
    target = a.target_floor or far_floor(cur, a.top_floor)
    k = (target - cur) % a.fw_floors
    log(f"  ● 지금 {cur}층 → 목표 {target}층: select 버튼을 {k}번 눌러 주세요 (출발 버튼은 아직 누르지 마세요)")
    end = now() + 60
    while now() < end:
        bridge.poll()
        if any(m.strip("# ").startswith(f"target {target}") for m in esp_log(bridge)):
            log(f"  ● 목표 {target}층 확인. 영상을 시작합니다 — '지금!' 에 출발(execute) 버튼")
            return
        time.sleep(0.02)
    log("  ※ 'target' 확인을 받지 못함 — 그대로 진행 (출발하지 않으면 not_departed)")


def wait_idle(bridge, timeout: float = 30.0, stable_s: float = 1.5) -> bool:
    """다음 시험 전: 카 정지 · 문 닫힘 · 연결됨이 stable_s 동안 이어짐 (도착 직후 문이 열리기 전 순간을 피함)."""
    end = now() + timeout
    since = None
    while now() < end:
        bridge.poll()
        esp_log(bridge)
        idle = bridge.link.link_up and bridge.link.car == "stopped" and bridge.link.door == "closed"
        if not idle:
            since = None
        elif since is None:
            since = now()
        elif now() - since >= stable_s:
            return True
        time.sleep(0.02)
    return False


def start_fw_sim(a) -> str:
    """실제 펌웨어(.ino)를 PC/Pi 에서 돌리는 시뮬레이터를 가상 시리얼(pty)에 붙인다. 포트 경로를 돌려준다."""
    import pty
    import subprocess
    import tempfile
    import tty
    sim_dir = os.path.join(HERE, "fw_sim")
    exe = os.path.join(sim_dir, "fw_sim")
    _, _, ino = a.esp32.partition(":")
    src = os.path.abspath(ino) if ino else os.path.join(ROOT, "Control", "ElevatorCar", "new_elev_refactored",
                                                        "original", "new_elev__1.ino")
    stale = os.path.exists(exe) and os.path.exists(src) and os.path.getmtime(src) > os.path.getmtime(exe)
    if ino or stale or not os.path.exists(exe):                 # 펌웨어가 바뀌었으면 다시 빌드
        subprocess.run(["sh", os.path.join(sim_dir, "build.sh")] + ([os.path.abspath(ino)] if ino else []),
                       check=True)
    master, slave = pty.openpty()
    tty.setraw(slave)
    port = os.ttyname(slave)
    fifo = os.path.join(tempfile.mkdtemp(prefix="fw_sim_"), "buttons")
    os.mkfifo(fifo)
    env = {**os.environ, "SIM_FLOOR_S": str(a.fake_floor_s), "SIM_BUTTONS": fifo, "SIM_FLOOR": str(a.floor or 1)}
    a._sim = subprocess.Popen([exe], stdin=master, stdout=master, env=env)
    a._sim_slave = slave
    a.depart = f"pipe:{fifo}"
    log(f"펌웨어 시뮬레이터: {port} (버튼 {fifo})")
    return port


def open_bridge(a):
    from door_control.esp32_bridge import Esp32Bridge
    if a.esp32 == "none":
        return None
    if a.esp32.startswith("sim"):
        br = Esp32Bridge(port=start_fw_sim(a), baud=a.baud)
    elif a.esp32 == "fake":
        import door_control.fake_esp32 as fe
        fe.FLOOR_TRAVEL_S = a.fake_floor_s
        br = Esp32Bridge(fake=True)
    if a.esp32 not in ("fake",) and not a.esp32.startswith("sim"):
        br = Esp32Bridge(port=a.esp32, baud=a.baud)
    end = now() + 6
    while now() < end and (br.link.door is None or br.link.car is None or "fl" not in br.link.snapshot):
        br.poll()
        time.sleep(0.02)
    global _esp_log_n
    for _, m in br.link.log:
        if m.startswith("#"):
            log(f"  esp32 {m}")
    _esp_log_n = len(br.link.log)
    if br.link.door is None or br.link.car is None:
        br._write('{"hb":0,"st":"normal"}\n')                  # Pi 복귀로 보고 → 상태를 다시 보냄
        end = now() + 2
        while now() < end and (br.link.door is None or br.link.car is None):
            br.poll()
            time.sleep(0.02)
    if a.floor:
        br._write(json.dumps({"cmd": "set_floor", "fl": a.floor}, separators=(",", ":")) + "\n")
        time.sleep(0.2)
        br._write('{"cmd":"reset"}\n')
        end = now() + 1.0
        while now() < end:
            br.poll()
            time.sleep(0.02)
    log(f"ESP32 {a.esp32}: hello={br.link.hello} door={br.link.door} car={br.link.car} "
        f"fl={br.link.snapshot.get('fl')} link={'up' if br.link.link_up else 'down'}")
    return br


# ====================================================================== main
def apply_arch(a, bridge, beams, cloud) -> Dict[str, str]:
    """--arch 에 맞춰 태스크별 스케줄링을 건다. mono 는 아무것도 하지 않는다 (예전 구조).

    sched·split
      안전 루프(이 프로세스의 메인 스레드)  코어 0, SCHED_FIFO 50
      ESP32 수신 스레드                     코어 0, SCHED_FIFO 49
      빔 센서 프로세스                      코어 0, SCHED_FIFO 48
      클라우드 전송 스레드                  nice +10
      비전 프로세스 (영상마다 새로 뜸)      코어 1~3, SCHED_OTHER, onnxruntime 스레드 3 (e2e_vision 에서)
      클립 인코딩·업로드 스레드            nice +10 (e2e_vision 에서)
      자세 해석 프로세스 (split)            코어 0, SCHED_OTHER (안전 루프가 선점)
    split 은 여기에 더해 안전 루프를 '입력이 오면 바로 깨는' 방식으로 돌린다 (ESP32·빔·비전 입력이 WAKE 를 켬).
    """
    st: Dict[str, str] = {}
    if a.arch == "mono":
        return {"all": "기본 (스케줄링 없음)"}
    safety = sorted(e2e_sched.cpus_safety())
    if bridge:
        for t in threading.enumerate():
            fn = getattr(t, "_target", None)
            if getattr(fn, "__self__", None) is bridge or getattr(fn, "__self__", None) is getattr(bridge, "io", None):
                st[f"esp32_{fn.__name__}"] = e2e_sched.apply(t.native_id, safety, fifo=49)
        if a.arch == "split":
            orig = bridge._rx.put

            def put(*x, **k):
                orig(*x, **k)
                WAKE.set()
            bridge._rx.put = put
    if beams and beams.proc:
        st["beam_sensor"] = e2e_sched.apply(beams.proc.pid, safety, fifo=48)
    if beams and a.arch == "split":
        beams.start_wakeup()
        st["beam_rx"] = e2e_sched.apply(beams._thread.native_id, safety, fifo=48)
    if cloud.link is not None:
        st["cloud"] = e2e_sched.apply(cloud.link._thread.native_id, nice=10)
    st["safety_loop"] = e2e_sched.apply(0, safety, fifo=50)       # 마지막: 이후 만드는 스레드·프로세스가 물려받음
    log("스케줄링: " + ", ".join(f"{k}={v}" for k, v in st.items()))
    if any("FIFO:" in v for v in st.values()):
        log("  ※ SCHED_FIFO 권한 없음 → 코어 고정·nice 만 적용. e2e/README.md '스케줄링 권한' 참고")
    return st


LAST_RUN_DIR: Optional[str] = None


def main(argv=None) -> int:
    global LAST_RUN_DIR
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("videos", nargs="*", default=[os.path.join(ROOT, "Vision", "videos")])
    ap.add_argument("--esp32", default="none",
                    help="none | fake | sim[:펌웨어.ino] (실제 펌웨어를 PC 에서) | /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--floor", type=int, help="실제 ESP32: 시작 전에 set_floor + reset (카가 이 층 마커 위에 있을 때)")
    ap.add_argument("--top-floor", type=int, default=3, help="키트의 꼭대기 층 (기본 3)")
    ap.add_argument("--fw-floors", type=int, default=FW_FLOORS, help="펌웨어 MAX_FLOOR (select 순환, 기본 3)")
    ap.add_argument("--target-floor", type=int, help="출발할 때 갈 층 (기본: 1층·꼭대기 층 중 더 먼 쪽)")
    ap.add_argument("--depart", default="prompt",
                    help="실제 ESP32 출발 방법: prompt (화면 안내에 맞춰 사람이 누름) | gpio:<select>,<execute> | pipe:<경로>")
    ap.add_argument("--fake-floor-s", type=float, default=2.0, help="가짜 ESP32·시뮬레이터 한 층 이동 시간")
    ap.add_argument("--trip-s", type=float,
                    help="--esp32 none 일 때 출발 뒤 도착까지 (영상에 도착이 없으면). 기본 (꼭대기층-1) × --fake-floor-s")
    ap.add_argument("--beam", default="scenario", help="scenario | gpio[:BCM핀, 기본 26] | udp[:포트]")
    ap.add_argument("--beam-port", type=int, default=5601, help="빔 센서 UDP 포트")
    ap.add_argument("--beam-invert", action="store_true", help="beam_sensor.py --invert (센서 극성이 반대일 때)")
    ap.add_argument("--beam-noise", action="store_true",
                    help="정상 영상에도 이동 중 빔 끊김을 한 번 넣음 (빔 노이즈 + 정상 → danger 면 오탐)")
    ap.add_argument("--cloud", default="none", choices=("none", "dry", "aws"))
    ap.add_argument("--aws-endpoint", default=os.environ.get("AWS_IOT_ENDPOINT"))
    ap.add_argument("--thing", default=os.environ.get("AWS_IOT_THING", "elevator_pi_01"))
    ap.add_argument("--cert-dir", default=os.environ.get("AWS_IOT_CERT_DIR"))
    ap.add_argument("--clip", default="none", choices=("none", "local", "s3"))
    ap.add_argument("--clip-bucket", default=os.environ.get("CLIP_BUCKET"))
    ap.add_argument("--clip-cred-endpoint", default=os.environ.get("AWS_IOT_CRED_ENDPOINT"))
    ap.add_argument("--events", default=EVENTS_JSON)
    ap.add_argument("--rules", default=RULES_JSON)
    ap.add_argument("--model", help="포즈 모델을 바꿔 시험 (예: Vision/models/yolo11n-pose_320.onnx)")
    ap.add_argument("--threads", type=int, default=0, help="onnxruntime 스레드 (0 = 설정 파일 값)")
    ap.add_argument("--loop-ms", type=float, default=10.0, help="안전 루프 주기 (split 은 최대 대기 시간)")
    ap.add_argument("--arch", default="split", choices=("mono", "sched", "split"),
                    help="split(기본): 자세 해석을 별도 프로세스로, 안전 루프는 입력이 오면 바로 깸 / "
                         "mono: 예전 구조(스케줄링 없음) / sched: mono + OS 스케줄링 — 비교용")
    ap.add_argument("--pose-fifo", type=int, default=40,
                    help="split: 자세 해석 프로세스 SCHED_FIFO 우선순위 (0 = 보통 우선순위)")
    ap.add_argument("--vision-cpus", default="all", choices=("rest", "all"),
                    help="sched·split 에서 비전 코어: all = 전부(기본, SCHED_FIFO 인 안전 루프가 선점), "
                         "rest = 0번 뺀 나머지 (SCHED_FIFO 권한이 없을 때)")
    ap.add_argument("--show", action="store_true",
                    help="데모 영상: 실행 중에는 기록만 하고, 모든 시험이 끝난 뒤 <결과>/demo/<영상>.mp4·.srt 를 만든다")
    ap.add_argument("--show-width", type=int, default=960, help="--show 영상 폭")
    ap.add_argument("--tail-s", type=float, default=1.0, help="영상이 끝난 뒤 더 기다리는 시간")
    ap.add_argument("--max-tail", type=float, default=20.0)
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--out", help="결과 폴더 (기본 out/e2e/<시각>_<모드>)")
    a = ap.parse_args(argv)
    if a.trip_s is None:
        a.trip_s = (a.top_floor - MIN_FLOOR) * a.fake_floor_s
    if a.cert_dir:
        a.cert_dir = os.path.expanduser(a.cert_dir)
    else:
        a.cert_dir = os.path.expanduser(f"~/.aws-iot/{a.thing}")

    import check_videos                                          # 영상 → 설정 파일 고르기 (같은 규칙)
    videos = list_videos(a.videos)
    if a.limit:
        videos = videos[:a.limit]
    if not videos:
        sys.exit("영상이 없습니다")
    table = json.load(open(a.events, encoding="utf-8"))
    rules = json.load(open(a.rules, encoding="utf-8")) if os.path.exists(a.rules) else {}
    mode = a.esp32 if a.esp32 in ("none", "fake") else ("sim" if a.esp32.startswith("sim") else "hw")
    run_dir = a.out or os.path.join(ROOT, "out", "e2e", time.strftime("%Y%m%d_%H%M%S") + f"_{mode}")
    rec = Recorder(run_dir)
    LAST_RUN_DIR = run_dir
    with open(os.path.join(run_dir, "run.json"), "w", encoding="utf-8") as f:
        json.dump({**vars(a), "videos": videos, "started": time.strftime("%Y-%m-%d %H:%M:%S"),
                   "host": os.uname().nodename, "machine": os.uname().machine}, f, ensure_ascii=False, indent=1)

    bridge = open_bridge(a)
    beams_gpio = None
    kind, _, arg = a.beam.partition(":")
    if kind == "gpio":
        beams_gpio = BeamUdp(a.beam_port, int(arg or 26), a.beam_invert)
    elif kind == "udp":
        beams_gpio = BeamUdp(int(arg or a.beam_port))
    elif kind != "scenario":
        sys.exit(f"--beam 을 모름: {a.beam}")
    if beams_gpio:
        cur = beams_gpio.current(2.0, bridge)
        log(f"빔 지금 값: {cur or '받지 못함'}" + ("  ※ 빔이 끊겨 있으면 시험마다 바로 래치된다" if cur == "broken" else ""))
    presser = None
    if bridge and a.esp32 != "fake" and a.depart != "prompt":
        kind, _, arg = a.depart.partition(":")
        if kind == "gpio":
            s, e = (int(x) for x in arg.split(","))
            presser = GpioPresser(s, e)
        elif kind == "pipe":
            presser = PipePresser(arg)
        if presser:
            presser.fw_floors = a.fw_floors
        else:
            sys.exit(f"--depart 를 모름: {a.depart}")
    cloud = Cloud(a.cloud, a.thing, a.aws_endpoint, a.cert_dir)
    if not cloud.wait_connected(bridge=bridge):
        log("※ AWS 연결이 아직 안 됨 — 이벤트는 큐에 쌓였다가 연결되면 나간다 (ack 시간은 그만큼 길게 나옴)")

    a.sched_status = apply_arch(a, bridge, beams_gpio, cloud)
    with open(os.path.join(run_dir, "run.json"), "r+", encoding="utf-8") as f:
        meta = json.load(f)
        meta.update({"arch": a.arch, "sched": a.sched_status})
        f.seek(0)
        json.dump(meta, f, ensure_ascii=False, indent=1)
        f.truncate()
    log(f"결과 폴더: {os.path.relpath(run_dir, ROOT)}  영상 {len(videos)}편 × {a.repeat}회  "
        f"esp32={a.esp32} beam={a.beam} cloud={a.cloud} clip={a.clip}")
    try:
        for rep in range(a.repeat):
            for i, v in enumerate(videos):
                name = stem(v)
                cfg = json.load(open(check_videos.choose_config(name), encoding="utf-8"))
                if a.model:
                    cfg["vision"]["pose_model"] = os.path.abspath(a.model)
                sc = build_scenario(name, table, a.beam_noise, a.trip_s if a.esp32 == "none" else None)
                log(f"\n[{i + 1}/{len(videos)}] {name}  ({label_of(name)})  출발 {sc['t_move']}s  "
                    f"빔 {[(round(t, 2), b) for t, b, _ in sc['beams']]}")
                if bridge and not wait_idle(bridge):
                    log("  ESP32 가 준비되지 않음 (카 정지·문 닫힘·연결) — 건너뜀")
                    rec.row("results", {"video": name, "error": "esp32_not_idle"})
                    continue
                if bridge and mode == "hw" and not presser and sc["t_move"] is not None:
                    preselect_target(bridge, a)
                trial = Trial(a, v, cfg, rules, sc, bridge, beams_gpio, presser, cloud, rec, run_dir)
                r = trial.run()
                r["repeat"] = rep
                log(f"  → {r.get('outcome')}  max={r.get('max_state')}  "
                    + "  ".join(f"{k}={r[k]}" for k in ("detect_delay_s", "danger_decision_ms", "esp_stop_rtt_ms",
                                                         "e2e_stop_ms", "cloud_ack_ms", "note") if k in r))
                if bridge:
                    operator_reset(bridge, a)
    except KeyboardInterrupt:
        log("중단")
    finally:
        cloud.close()
        if bridge:
            bridge.close()
        if getattr(a, "_sim", None):
            a._sim.terminate()
        if a.arch != "mono":                                    # 같은 프로세스에서 다음 실행(--compare-arch)에 물려주지 않음
            e2e_sched.apply(0, range(e2e_sched.N_CPU), other=True)
        if beams_gpio:
            beams_gpio.close()
        rec.close()

    from e2e_report import report
    text = report([run_dir])
    with open(os.path.join(run_dir, "report.md"), "w", encoding="utf-8") as f:
        f.write(text)
    print("\n" + text)
    log(f"저장: {os.path.relpath(run_dir, ROOT)}/report.md")
    if a.show:                                                  # 시험이 다 끝난 뒤라 실시간 처리에 영향 없음
        from e2e_show import render_dir
        log("\n데모 영상 만드는 중 (시험은 끝남)…")
        render_dir(run_dir, a.show_width, log=log)
    return 0


if __name__ == "__main__":
    sys.exit(main())
