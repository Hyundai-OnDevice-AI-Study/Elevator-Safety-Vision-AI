"""ESP32 시리얼 프로토콜 (Control/PROTOCOL.md) 의 Pi 쪽 처리 — 입출력 없는 순수 클래스.

ESP32 → Pi : 받은 줄(str)을 넣으면 상태 머신에 넣을 DeviceEvent 가 나온다.
Pi → ESP32 : 명령 대신 상태(st: normal / warning / danger) 하나만 보낸다. 하트비트에 실어 200 ms 마다 보내고,
             바뀌면 바로 한 번 더 보낸다. 줄 하나가 유실돼도 다음 하트비트가 맞춰 주므로 seq·ack·재전송이 없다.
시리얼 읽기/쓰기는 esp32_bridge.py 가 한다. 그래서 테스트·가짜 ESP32 에서 같은 코드를 쓴다.
시간은 호출하는 쪽이 넘기는 now (time.monotonic 초) 만 쓴다.
"""
from __future__ import annotations

import json
from typing import Any, Dict, List, Optional, Tuple

from door_common.messages import DeviceEvent

PROTO_VERSION = 2

STATES = ("normal", "warning", "danger")
DOOR_VALUES = {"open", "closing", "closed"}
CAR_VALUES = {"stopped", "moving"}
RESCUE_VALUES = {"start", "done", "failed"}

DEFAULTS = {
    "hb_period_s": 0.2,          # Pi → ESP32 하트비트 간격
    "link_timeout_s": 0.6,       # ESP32 하트비트가 이만큼 없으면 연결 끊김
}

LINK_FAULT = "esp32_link"


def encode(obj: Dict[str, Any]) -> str:
    return json.dumps(obj, separators=(",", ":")) + "\n"


class Esp32Link:
    def __init__(self, start_ts: float = 0.0, **cfg):
        self.cfg = {**DEFAULTS, **cfg}
        self.hb_seq = 0
        self.st = "normal"                         # ESP32 로 보내는 상태
        self.last_rx_hb: float = start_ts          # 처음에는 시작 시각 기준으로 기다림
        self.last_tx_hb: Optional[float] = None
        self.link_up = True                        # 처음엔 끊김 보고 안 함 → 타임아웃 지나면 down
        self.door: Optional[str] = None            # 마지막으로 Pi 가 아는 ESP32 상태
        self.car: Optional[str] = None
        self.snapshot: Dict[str, Any] = {}         # 마지막 하트비트 내용 (fl)
        self.hello: Optional[Dict[str, Any]] = None
        self.log: List[Tuple[float, str]] = []     # 버린 줄 등 (사람이 볼 것)
        self.hb_enabled = True                     # 끊김 시험용 (브리지의 quiet)

    # ------------------------------------------------------------ ESP32 → Pi
    def feed_line(self, line: str, now: float) -> List[DeviceEvent]:
        """받은 줄 하나 처리. 상태 머신에 넣을 DeviceEvent 목록을 돌려준다."""
        line = line.strip()
        if not line:
            return []
        if line.startswith("#"):
            self.log.append((now, line))
            return []
        try:
            d = json.loads(line)
            if not isinstance(d, dict):
                raise ValueError
        except ValueError:
            self.log.append((now, f"bad line: {line!r}"))
            return []

        out: List[DeviceEvent] = []
        if "hb" in d:                                # {"hb":n,"fl":2}
            self.last_rx_hb = now
            self.snapshot = d
        elif "hello" in d:
            self.last_rx_hb = now
            self.hello = d
            self.door = self.car = None              # ESP32 재부팅 → 이어서 오는 상태를 그대로 받음
            if d.get("proto") not in (None, PROTO_VERSION):
                self.log.append((now, f"proto mismatch: esp32={d.get('proto')} pi={PROTO_VERSION}"))
        elif "kind" in d and "value" in d:
            if d["kind"] in ("door", "car"):
                out += self._sync(d["kind"], d["value"], now)
            elif d["kind"] == "fault":
                out.append(DeviceEvent(now, "fault", str(d["value"])))
            elif d["kind"] == "rescue" and d["value"] in RESCUE_VALUES:
                out.append(DeviceEvent(now, "rescue", d["value"]))
            else:
                self.log.append((now, f"unknown kind: {line}"))
        else:
            self.log.append((now, f"unknown line: {line}"))

        if not self.link_up and now - self.last_rx_hb <= self.cfg["link_timeout_s"]:
            self.link_up = True
            out.append(DeviceEvent(now, "fault", "clear"))
            self.log.append((now, "link up"))
        return out

    def _sync(self, kind: str, value: Optional[str], now: float) -> List[DeviceEvent]:
        valid = DOOR_VALUES if kind == "door" else CAR_VALUES
        if value not in valid:
            self.log.append((now, f"bad {kind} value: {value}"))
            return []
        if getattr(self, kind) == value:
            return []
        setattr(self, kind, value)
        return [DeviceEvent(now, kind, value)]

    # ------------------------------------------------------------ Pi → ESP32
    def _hb_line(self, now: float) -> str:
        self.hb_seq = self.hb_seq % 65535 + 1
        self.last_tx_hb = now
        return encode({"hb": self.hb_seq, "st": self.st})

    def set_state(self, st: str, now: float) -> Optional[str]:
        """ESP32 로 보낼 상태를 바꾼다. 바뀌었으면 바로 보낼 줄을, 아니면 None 을 돌려준다."""
        if st not in STATES:
            raise ValueError(f"프로토콜에 없는 상태: {st}")
        if st == self.st:
            return None
        self.st = st
        return self._hb_line(now) if self.hb_enabled else None

    def tick(self, now: float) -> Tuple[List[str], List[DeviceEvent]]:
        """시간이 흘러 생기는 일: 하트비트(상태) 송신, 연결 끊김. (보낼 줄, 상태 머신에 넣을 이벤트)"""
        lines: List[str] = []
        events: List[DeviceEvent] = []
        c = self.cfg
        if self.hb_enabled and (self.last_tx_hb is None or now - self.last_tx_hb >= c["hb_period_s"]):
            lines.append(self._hb_line(now))
        if self.link_up and now - self.last_rx_hb > c["link_timeout_s"]:
            self.link_up = False
            self.log.append((now, "link down"))
            events.append(DeviceEvent(now, "fault", LINK_FAULT))
        return lines, events
