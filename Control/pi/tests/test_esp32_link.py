"""PROTOCOL.md 시험: Pi 쪽 Esp32Link 와 가짜 ESP32 를 시뮬레이션 시간으로 맞물려 돌린다.  (Control/pi 에서 python -m pytest -q)

"""
import json
import os
import sys
import time

_HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))          # Control/pi
_ROOT = os.path.dirname(os.path.dirname(_HERE))
for _d in (_HERE, os.path.join(_ROOT, "Analysis")):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from door_control.esp32_link import LINK_FAULT, PROTO_VERSION, Esp32Link  # noqa: E402
from door_control.fake_esp32 import FakeEsp32  # noqa: E402
from door_common.messages import DeviceEvent  # noqa: E402


class Rig:
    """Pi(Esp32Link) ↔ 가짜 ESP32 를 10 ms 씩 진행. hb_enabled / esp_dead 로 한쪽 하트비트를 끊는다."""

    def __init__(self):
        self.t = 0.0
        self.link = Esp32Link(start_ts=0.0)
        self.esp = FakeEsp32(0.0)
        self.events = []          # (t, kind, value)
        self.esp_lines = []       # ESP32 가 보낸 줄 (dict, '#' 줄은 str)
        self.pi_lines = []        # Pi 가 보낸 줄 (dict)
        self.esp_dead = False

    def _to_pi(self, lines):
        for ln in lines:
            s = ln.strip()
            self.esp_lines.append(s if s.startswith("#") else json.loads(s))
            for ev in self.link.feed_line(ln, self.t):
                self.events.append((self.t, ev.kind, ev.value))

    def _to_esp(self, lines):
        for ln in lines:
            self.pi_lines.append(json.loads(ln))
            self._to_pi(self.esp.feed_line(ln, self.t))

    def run(self, seconds):
        end = self.t + seconds
        while self.t < end - 1e-9:
            self.t = round(self.t + 0.01, 6)
            if not self.esp_dead:
                self._to_pi(self.esp.step(self.t))
            lines, evs = self.link.tick(self.t)
            self.events += [(self.t, e.kind, e.value) for e in evs]
            self._to_esp(lines)

    def state(self, st):
        line = self.link.set_state(st, self.t)
        if line:
            self._to_esp([line])

    def go(self, floor):
        self._to_pi(self.esp.press_go(floor, self.t))

    def ev(self, kind=None):
        return [(k, v) for _, k, v in self.events if kind is None or k == kind]

    def json_lines(self, key):
        return [d for d in self.esp_lines if isinstance(d, dict) and key in d]

    def clear(self):
        self.events.clear()
        self.esp_lines.clear()


def test_1_boot_reports_state_and_heartbeat():
    r = Rig()
    r.run(1.0)
    assert r.link.hello["proto"] == PROTO_VERSION
    assert r.ev() == [("door", "closed"), ("car", "stopped")]
    hbs = r.json_lines("hb")
    assert 4 <= len(hbs) <= 6                                         # 200 ms 마다
    assert set(hbs[0]) == {"hb", "fl"}                                # 하트비트에는 hb, fl 만
    assert r.link.link_up


def test_2_trip_sequence_reports_changes_immediately():
    r = Rig()
    r.run(0.1)
    r.clear()
    r.go(3)
    r.run(6.0)
    assert r.ev() == [("car", "moving"), ("car", "stopped"), ("door", "open"), ("door", "closing"), ("door", "closed")]
    assert r.esp.floor == 3 and r.link.snapshot["fl"] == 3


def test_pi_heartbeat_carries_state_and_change_is_sent_at_once():
    r = Rig()
    r.run(0.5)
    assert {d.get("st") for d in r.pi_lines} == {"normal"}
    n = len(r.pi_lines)
    r.state("warning")
    assert r.pi_lines[n:] == [{"hb": r.link.hb_seq, "st": "warning"}]   # 하트비트를 기다리지 않음
    r.run(0.5)
    assert r.esp.st == "warning" and all(d["st"] == "warning" for d in r.pi_lines[n:])


def test_warning_while_moving_slows_down():
    def trip(st):
        r = Rig()
        r.run(0.1)
        r.go(4)
        r.run(1.2)                                                    # 출발 후
        r.state(st)
        t0 = r.t
        while r.esp.car == "moving":
            r.run(0.1)
        return r.t - t0
    assert trip("warning") > trip("normal") + 0.5


def test_danger_while_moving_stops_returns_and_holds_door_until_reset():
    r = Rig()
    r.run(0.1)
    r.go(4)                                                           # 1층 → 4층
    r.run(2.0)
    assert r.esp.car == "moving" and r.esp.floor >= 2
    r.clear()
    r.state("danger")
    assert r.ev("car")[0] == ("car", "stopped")                       # 즉시 정지
    r.run(5.0)
    assert r.esp.floor == 1                                           # 출발층으로 복귀
    assert r.ev("rescue") == [("rescue", "start"), ("rescue", "done")]
    assert r.ev("door")[-1] == ("door", "open")
    r.run(3.0)
    assert r.esp.door == "open" and r.esp.es                          # 관리자 초기화 전까지 열어 둠
    r.go(3)
    r.run(1.0)
    assert r.esp.car == "stopped"                                     # 래치 중 버튼 무시
    r.state("normal")                                                 # 관리자 초기화 (danger 해제)
    r.run(3.0)
    assert not r.esp.es and r.esp.door == "closed"


def test_danger_while_stopped_does_nothing():
    r = Rig()
    r.run(0.1)
    r.state("danger")
    r.run(1.0)
    assert not r.esp.es and r.ev("rescue") == []                      # 정지 상황은 범위 밖


def test_pi_lost_blocks_departure_but_finishes_trip():
    r = Rig()
    r.run(0.1)
    r.link.hb_enabled = False
    r.run(0.8)
    assert not r.esp.pi_alive
    r.clear()
    r.go(2)
    r.run(2.0)
    assert ("car", "moving") not in r.ev()
    # 이동 중 끊김 → 이번 이동은 끝낸다
    r.link.hb_enabled = True
    r.run(0.3)
    r.go(3)
    r.run(1.2)
    assert r.esp.car == "moving"
    r.link.hb_enabled = False
    r.run(3.0)
    assert r.esp.floor == 3 and r.esp.car == "stopped"


def test_pi_back_gets_current_state_again():
    r = Rig()
    r.run(0.3)
    r.link.hb_enabled = False
    r.run(0.8)
    r.clear()
    r.link.hb_enabled = True
    r.run(0.3)
    assert ("door", "closed") in [(d["kind"], d["value"]) for d in r.json_lines("kind")]


def test_link_down_and_up_events():
    r = Rig()
    r.run(0.5)
    r.esp_dead = True
    r.run(1.0)
    assert ("fault", LINK_FAULT) in r.ev("fault")
    assert not r.link.link_up
    r.clear()
    r.esp_dead = False
    r.run(0.3)
    assert r.ev("fault") == [("fault", "clear")]


def test_ignores_debug_and_garbage():
    link = Esp32Link(start_ts=0.0)
    assert link.feed_line("# Moving Up", 0.1) == []
    assert link.feed_line("Floor Detected!", 0.1) == []
    assert link.feed_line('{"kind":"door","value":"ajar"}', 0.1) == []
    assert link.feed_line('{"ack":3}', 0.1) == []                     # 예전 펌웨어의 ack 도 무시
    assert len(link.log) == 4


def test_rescue_and_fault_events_pass_through():
    link = Esp32Link(start_ts=0.0)
    evs = (link.feed_line('{"kind":"rescue","value":"start"}', 0.1) +
           link.feed_line('{"kind":"fault","value":"rescue_timeout"}', 0.2))
    assert [(e.kind, e.value) for e in evs] == [("rescue", "start"), ("fault", "rescue_timeout")]


def test_unknown_state_rejected():
    link = Esp32Link()
    try:
        link.set_state("stop", 0.0)
    except ValueError:
        return
    raise AssertionError("ValueError 가 나야 함")


def test_with_state_machine_end_to_end():
    """상태 머신 → st → 가짜 ESP32: 이동 중 빔 + 비전 → danger → 정지·복귀 → 관리자 리셋 → normal."""
    from door_analysis.state import DANGER_MOVING, SafetyStateMachine
    r = Rig()
    sm = SafetyStateMachine({}, door="closed", car="stopped", start_ts=0.0)
    r.run(0.1)
    r.go(4)
    t = 0.0
    while t < 1.5:
        r.run(0.05)
        t += 0.05
        sm.on_pose(r.t, 0, [])
        for _, k, v in r.events:
            sm.handle(DeviceEvent(r.t, k, v))
        r.events.clear()
    assert sm.inp.car == "moving"
    sm.on_pose(r.t, 3, [])                                            # 비전: 흐트러짐
    sm.handle(DeviceEvent(r.t, "beam", "top_blocked"))                # 빔 끊김
    assert sm.state == DANGER_MOVING and sm.esp32_state == "danger"
    r.state(sm.esp32_state)
    r.run(5.0)
    assert r.esp.floor == 1 and r.esp.door == "open"
    for _, k, v in r.events:                                          # 정지·복귀·문 열림 보고를 Pi 로
        sm.handle(DeviceEvent(r.t, k, v))
    assert sm.state == DANGER_MOVING                                  # 관리자 리셋 전까지 유지
    sm.handle(DeviceEvent(r.t, "operator", "reset"))
    r.state(sm.esp32_state)
    assert sm.esp32_state == "normal"
    r.run(3.0)
    assert not r.esp.es


def test_bridge_with_fake_transport_realtime():
    """실제 스레드·시간으로: 가짜 ESP32 이동 중 danger."""
    from door_control.esp32_bridge import Esp32Bridge
    br = Esp32Bridge(fake=True)
    evs = []
    try:
        t_end = time.monotonic() + 0.3
        while time.monotonic() < t_end:
            evs += br.poll()
            time.sleep(0.02)
        br.io.press_go(3)
        t_end = time.monotonic() + 0.3
        while time.monotonic() < t_end:
            evs += br.poll()
            time.sleep(0.02)
        br.set_state("danger")
        t_end = time.monotonic() + 0.4
        while time.monotonic() < t_end:
            evs += br.poll()
            time.sleep(0.02)
    finally:
        br.close()
    kv = [(e.kind, e.value) for e in evs if isinstance(e, DeviceEvent)]
    assert kv[:2] == [("door", "closed"), ("car", "stopped")]
    assert ("car", "moving") in kv and ("rescue", "start") in kv
