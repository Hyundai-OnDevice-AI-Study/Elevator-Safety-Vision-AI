"""IR 브레이크빔 센서 1개 → DeviceEvent(kind="beam", value="broken" | "unbroken") 을 UDP 로 해석 프로세스에 보낸다.

    python -m door_control.beam_sensor                       # GPIO26, 127.0.0.1:5601 로 전송
    python -m door_control.beam_sensor --pin 26 --host 127.0.0.1 --port 5601
    python -m door_control.beam_sensor --fake                # GPIO 없이: 키보드 b(broken) / u(unbroken) / q

센서는 '지금 값'만 보낸다. 래치(한 번 끊기면 관리자 리셋까지 유지)와 '문이 닫힌 뒤에만 본다' 판단은
해석 쪽 상태 머신(Analysis/door_analysis/state.py)이 한다. 그래서 카가 움직일 때만 보내는 식의 거름은 하지 않는다.

  - 디바운스: 값이 debounce_s 동안 같아야 바뀐 것으로 본다.
  - 바뀌면 바로 보내고, UDP 유실에 대비해 resend_s 마다 지금 값을 다시 보낸다 (해석 쪽은 같은 값이 와도 무해).
  - 시각(ts)은 보내는 쪽 monotonic 이다. 해석 쪽은 받은 시각으로 다시 찍는다 (Pi 가 둘로 나뉘어도 동작).

극성: Adafruit 류 수신부는 빔이 끊기면 출력이 LOW. pull_up=True 인 gpiozero 는 LOW 일 때 value=1 이므로
기본은 value==1 → broken. 배선·센서가 반대면 --invert. (처음 설치 때 손으로 가려 보고 로그로 확인할 것)
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from typing import Callable, Optional

if __package__ in (None, ""):                       # 파일로 직접 실행해도 import 되도록
    _here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, os.path.dirname(_here))
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(_here))), "common"))

from door_common.messages import DeviceEvent, now  # noqa: E402

BROKEN, UNBROKEN = "broken", "unbroken"


class BeamSensor:
    """read_raw() 가 '끊김이면 True' 를 돌려주면 된다. GPIO 와 분리해 두어 테스트에서 가짜를 넣는다."""

    def __init__(self, read_broken: Callable[[], bool], publish: Callable[[DeviceEvent], None],
                 debounce_s: float = 0.02, resend_s: float = 0.5, log: Optional[Callable[[str], None]] = None):
        self.read_broken = read_broken
        self.publish = publish
        self.debounce_s = debounce_s
        self.resend_s = resend_s
        self.log = log or (lambda s: None)
        self.value: Optional[str] = None             # 디바운스 뒤 확정 값
        self._cand: Optional[str] = None
        self._cand_ts = 0.0
        self._last_tx = -1e9

    def step(self, t: Optional[float] = None) -> Optional[str]:
        """한 번 읽고 필요하면 보낸다. 새로 확정된 값이 있으면 그 값을 돌려준다."""
        t = now() if t is None else t
        raw = BROKEN if self.read_broken() else UNBROKEN
        if raw != self._cand:
            self._cand, self._cand_ts = raw, t
        changed = None
        if raw != self.value and t - self._cand_ts >= self.debounce_s:
            self.value = changed = raw
            self.log(f"beam {raw}")
        if self.value is not None and (changed or t - self._last_tx >= self.resend_s):
            self.publish(DeviceEvent(t, "beam", self.value))
            self._last_tx = t
        return changed


def _gpio_reader(pin: int, invert: bool) -> Callable[[], bool]:
    from gpiozero import DigitalInputDevice
    dev = DigitalInputDevice(pin, pull_up=True)
    return (lambda: dev.value == 0) if invert else (lambda: dev.value == 1)


def _fake_reader() -> Callable[[], bool]:
    import queue
    import threading
    q: "queue.Queue[str]" = queue.Queue()
    state = {"broken": False}

    def reader():
        for ln in sys.stdin:
            q.put(ln.strip().lower())
        q.put("q")
    threading.Thread(target=reader, daemon=True).start()

    def read() -> bool:
        while not q.empty():
            c = q.get()
            if c in ("q", "quit"):
                raise KeyboardInterrupt
            if c in ("b", BROKEN):
                state["broken"] = True
            elif c in ("u", UNBROKEN):
                state["broken"] = False
        return state["broken"]
    return read


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="IR 브레이크빔 → UDP DeviceEvent(beam)")
    ap.add_argument("--pin", type=int, default=26)
    ap.add_argument("--host", default="127.0.0.1", help="해석 프로세스 주소")
    ap.add_argument("--port", type=int, default=5601, help="해석 프로세스의 빔 수신 포트")
    ap.add_argument("--invert", action="store_true", help="value==0 을 broken 으로 (배선·센서 극성이 반대일 때)")
    ap.add_argument("--debounce", type=float, default=0.02, help="초")
    ap.add_argument("--resend", type=float, default=0.5, help="지금 값을 다시 보내는 주기(초)")
    ap.add_argument("--period", type=float, default=0.005, help="읽기 주기(초)")
    ap.add_argument("--fake", action="store_true", help="GPIO 없이 키보드 b/u 로 시험")
    a = ap.parse_args(argv)

    from door_common.transport import UdpPublisher
    pub = UdpPublisher(a.host, a.port)
    t0 = now()
    log = lambda s: print(f"[{now() - t0:7.2f}] {s}", flush=True)
    read = _fake_reader() if a.fake else _gpio_reader(a.pin, a.invert)
    sensor = BeamSensor(read, pub.publish, a.debounce, a.resend, log)
    log(f"beam sensor {'fake' if a.fake else f'GPIO{a.pin}'} → udp {a.host}:{a.port}")
    try:
        while True:
            sensor.step()
            time.sleep(a.period)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
