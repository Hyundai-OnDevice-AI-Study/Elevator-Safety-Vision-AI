"""가짜 ESP32 — Control/PROTOCOL.md 대로 움직이는 미니어처 엘리베이터 흉내.

펌웨어가 없어도 Pi 브리지·상태 머신 연동을 시험하기 위한 것이다. 동시에 '펌웨어가 이렇게 동작해야 한다'는
참고 구현이기도 하다 (loop 한 번에 조금씩 진행, delay 로 기다리지 않음).

Pi 가 하트비트에 실어 보내는 상태(st)에 따라 스스로 움직인다 (카가 움직이는 중일 때만).
  warning : 이번 이동을 느리게
  danger  : 비상정지(es 래치) → 출발층으로 복귀 → 문 열고 유지 (rescue start/done 보고)
  danger 가 풀리면(관리자 초기화) es 해제 → 문이 평소처럼 닫힘

입출력 없는 순수 클래스: feed_line(줄) · step(now) · press_go(층) 이 내보낼 줄 목록을 돌려준다.
"""
from __future__ import annotations

import json
from typing import Any, Dict, List, Optional

from .esp32_link import PROTO_VERSION, STATES, encode

DOOR_MOVE_S = 0.6        # 서보가 다 열리거나 닫히는 데 걸리는 시간 (센서 없는 안 A)
DOOR_DWELL_S = 2.0       # 다 열린 뒤 자동으로 닫기 시작할 때까지
FLOOR_TRAVEL_S = 1.0     # 한 층 이동 시간
HB_PERIOD_S = 0.2
PI_TIMEOUT_S = 0.6
MIN_FLOOR, MAX_FLOOR = 1, 5


class FakeEsp32:
    def __init__(self, now: float = 0.0, floor: int = 1):
        self.floor = floor
        self.target: Optional[int] = None         # 가려는 층 (문이 닫히면 출발)
        self.moving_dir = 0                       # +1 / -1 / 0
        self.next_floor_ts = 0.0
        self.door = "closed"                      # open / opening / closing / closed (opening 은 보고 안 함)
        self.door_ts = now                        # 문 동작 시작 또는 열림 완료 시각
        self.st = "normal"                        # Pi 가 보낸 상태
        self.es = False                           # 비상정지 래치 (st 가 danger 에서 풀릴 때 해제)
        self.slow = False                         # 이번 이동을 느리게
        self.departure: Optional[int] = None      # 이번 이동의 출발층 (복귀용)
        self.rescue = False                       # 출발층으로 복귀 중
        self.last_pi_hb = now
        self.pi_alive = True
        self.hb_seq = 0
        self.last_hb_tx: Optional[float] = None
        self.reported: Dict[str, str] = {}
        self.booted = False

    # ------------------------------------------------------------ 보고
    @property
    def car(self) -> str:
        return "moving" if self.moving_dir else "stopped"

    def _report(self, kind: str, value: str) -> List[str]:
        if self.reported.get(kind) == value:
            return []
        self.reported[kind] = value
        return [encode({"kind": kind, "value": value})]

    def _door_reported_value(self) -> Optional[str]:
        return {"open": "open", "closing": "closing", "closed": "closed"}.get(self.door)

    def _status_lines(self) -> List[str]:
        out = []
        dv = self._door_reported_value()
        if dv:
            out += self._report("door", dv)
        out += self._report("car", self.car)
        return out

    # ------------------------------------------------------------ Pi → ESP32
    def feed_line(self, line: str, now: float) -> List[str]:
        try:
            d: Dict[str, Any] = json.loads(line)
        except ValueError:
            return [f"# bad line {line.strip()!r}\n"]
        if "hb" not in d:
            return [f"# unknown line {line.strip()!r}\n"]
        out: List[str] = []
        self.last_pi_hb = now
        if not self.pi_alive:
            self.pi_alive = True
            self.reported.clear()                       # Pi 가 다시 왔음 → 현재 상태를 다시 보냄
            out += ["# pi back\n"] + self._status_lines()
        st = d.get("st", "normal")
        if st in STATES and st != self.st:
            out += self._apply_state(self.st, st, now)
            self.st = st
        return out

    def _apply_state(self, old: str, new: str, now: float) -> List[str]:
        out: List[str] = []
        if new == "danger" and self.moving_dir and not self.es and not self.rescue:
            self.es = True                              # 비상정지 → 출발층 복귀
            self.moving_dir, self.target, self.slow = 0, None, False
            out += self._report("car", "stopped") + ["# EMERGENCY STOP\n"]
            if self.departure is not None:
                out.append(encode({"kind": "rescue", "value": "start"}))
                self.rescue, self.target = True, self.departure
                if self.floor != self.target:
                    self.moving_dir = 1 if self.target > self.floor else -1
                    self.next_floor_ts = now + FLOOR_TRAVEL_S
        elif new == "warning" and self.moving_dir and not self.slow and not self.rescue:
            self.slow = True                            # 지금 구간부터 느리게
            self.next_floor_ts = now + (self.next_floor_ts - now) * 2
            out.append("# slow down\n")
        if old == "danger" and new != "danger" and self.es:
            self.es = False                             # 관리자 초기화 → 래치 해제, 문은 평소처럼 닫힘
            out.append("# emergency reset\n")
        return out

    # ------------------------------------------------------------ 버튼
    def press_go(self, floor: int, now: float) -> List[str]:
        if not MIN_FLOOR <= floor <= MAX_FLOOR:
            return [f"# bad floor {floor}\n"]
        if self.es or not self.pi_alive or self.moving_dir:
            why = "es" if self.es else "no_pi" if not self.pi_alive else "moving"
            return [f"# go {floor} ignored ({why})\n"]
        if floor == self.floor:
            self.target = None
            if self.door in ("closed", "closing"):
                self.door, self.door_ts = "opening", now
            return [f"# already at {floor}\n"]
        self.target = floor
        if self.door in ("open", "opening"):
            self.door, self.door_ts = "closing", now
        return [f"# go {floor}\n"]

    # ------------------------------------------------------------ loop() 한 번
    def step(self, now: float) -> List[str]:
        out: List[str] = []
        if not self.booted:
            self.booted = True
            out += [encode({"hello": 1, "fw": "fake-0.2", "proto": PROTO_VERSION})] + self._status_lines()

        # Pi 감시
        if self.pi_alive and now - self.last_pi_hb > PI_TIMEOUT_S:
            self.pi_alive = False
            out.append("# pi lost: departures blocked\n")

        # 문 (비상정지 래치 중에는 열린 문을 닫지 않음: 복귀 후 관리자 초기화까지 유지)
        if self.door == "opening" and now - self.door_ts >= DOOR_MOVE_S:
            self.door, self.door_ts = "open", now
        elif self.door == "open" and now - self.door_ts >= DOOR_DWELL_S and not self.es:
            self.door, self.door_ts = "closing", now
        elif self.door == "closing" and now - self.door_ts >= DOOR_MOVE_S:
            self.door, self.door_ts = "closed", now

        # 카: 출발 (문이 닫혔고 막는 것이 없을 때. 출발 직전에 다시 확인)
        if self.target is not None and not self.moving_dir and self.door == "closed" and not self.rescue:
            if not self.es and self.pi_alive:
                self.moving_dir = 1 if self.target > self.floor else -1
                self.next_floor_ts = now + FLOOR_TRAVEL_S
                self.departure = self.floor
        # 카: 이동 (Pi 가 끊겨도 이번 이동은 끝낸다)
        if self.moving_dir and now >= self.next_floor_ts:
            self.floor += self.moving_dir
            if self.floor == self.target:
                self.moving_dir, self.target, self.slow = 0, None, False
                self.door, self.door_ts = "opening", now
            else:
                self.next_floor_ts = now + FLOOR_TRAVEL_S * (2 if self.slow else 1)
        if self.rescue and not self.moving_dir:          # 출발층 도착 (또는 이미 출발층) → 문 열기
            self.rescue, self.target, self.departure = False, None, None
            if self.door == "closed":
                self.door, self.door_ts = "opening", now
            out.append(encode({"kind": "rescue", "value": "done"}))

        out += self._status_lines()

        if self.last_hb_tx is None or now - self.last_hb_tx >= HB_PERIOD_S:
            self.last_hb_tx = now
            self.hb_seq = self.hb_seq % 65535 + 1
            out.append(encode({"hb": self.hb_seq, "fl": self.floor}))
        return out
