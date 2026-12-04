"""상태 머신 테스트: 메시지를 순서대로 넣고 상태·명령을 확인한다.  (Analysis/ 에서 python -m pytest -q)"""
import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for _d in ("Analysis",):
    if os.path.join(_ROOT, _d) not in sys.path:
        sys.path.insert(0, os.path.join(_ROOT, _d))

from door_analysis.state import (DANGER_MOVING, DOOR_OPEN, FAULT, MONITORING, SLOW_OBSERVE,  # noqa: E402
                                 WARNING, SafetyStateMachine)
from door_common.messages import ActionCommand, DeviceEvent, StateChange  # noqa: E402


def cmds(outs):
    return [(m.target, m.action) for m in outs if isinstance(m, ActionCommand)]


def states(outs):
    return [m.state for m in outs if isinstance(m, StateChange)]


class Sim:
    """시각을 0.1초씩 올리며 자세를 넣는 도우미. 비전 타임아웃이 안 나도록 매 단계 자세를 넣는다."""

    def __init__(self, rules=None, door="closed", car="stopped"):
        self.sm = SafetyStateMachine(rules or {}, door=door, car=car, start_ts=0.0)
        self.t = 0.0
        self.log = []

    def pose(self, level=0, seconds=0.1, **kw):
        out = []
        end = self.t + seconds
        while self.t < end - 1e-9:
            self.t = round(self.t + 0.1, 3)
            out += self.sm.on_pose(self.t, level, [], **kw)
        self.log += out
        return out

    def dev(self, kind, value):
        out = self.sm.on_device(DeviceEvent(self.t, kind, value))
        self.log += out
        return out

    def beam(self, broken):
        return self.dev("beam", "broken" if broken else "unbroken")


def test_door_cycle():
    s = Sim(door="open")
    assert s.sm.state == DOOR_OPEN
    s.pose(0)
    out = s.dev("door", "closing")
    assert states(out) == [MONITORING] and ("buzzer", "off") in cmds(out)
    assert states(s.dev("door", "open")) == [DOOR_OPEN]


def test_pose_alone_warns_and_clears_after_hold():
    s = Sim(car="moving")
    s.pose(0, 0.5)
    out = s.pose(3)
    assert states(out) == [WARNING] and s.sm.esp32_state == "normal"    # 비전만 → 경고 (ESP32 는 할 일 없음)
    assert ("beacon", "yellow") in cmds(out)
    s.pose(0, 1.4)
    assert s.sm.state == WARNING                       # 경고 유지 시간 1.5초
    out = s.pose(0, 0.3)
    assert states(out) == [MONITORING]


def test_pose_caution_alone_does_nothing():
    s = Sim()
    s.pose(2, 1.0)
    assert s.sm.state == MONITORING


def test_leaning_warns():
    s = Sim()
    out = s.pose(0, leaning=True)
    assert states(out) == [WARNING]
    say = [m.params["text"] for m in out if isinstance(m, ActionCommand) and m.target == "voice"]
    assert say and "기대" in say[0]


def test_pet_near_door_warns():
    s = Sim()
    out = s.pose(0, pet_near=True)
    assert states(out) == [WARNING]


def test_no_car_or_door_commands():
    """ESP32 로는 상태만 보낸다. 상태 머신은 car/door 명령을 만들지 않는다."""
    s = Sim(car="moving")
    s.pose(3, 0.5)
    s.beam(True)
    s.dev("car", "stopped")
    s.dev("door", "open")
    s.dev("operator", "reset")
    assert not [c for c in cmds(s.log) if c[0] in ("car", "door")]


def test_beam_while_stopped_is_out_of_scope():
    s = Sim()
    s.pose(0, 0.5)
    s.beam(True)
    s.pose(0, 0.5)
    assert s.sm.state == MONITORING                    # 정지 상황은 다루지 않음


def test_beam_ignored_while_door_open_and_before_settle():
    s = Sim(door="open", car="moving")
    s.pose(0)
    s.beam(True)                                # 문이 열려 있을 때는 사람이 지나가며 끊음
    s.pose(0, 0.5)
    assert s.sm.state == DOOR_OPEN
    s.beam(False)
    s.dev("door", "closed")
    s.beam(True)                             # 문 닫힘 직후(settle_s 전)의 흔들림
    s.beam(False)
    s.pose(0, 1.0)
    assert s.sm.state == MONITORING


def test_beam_blocked_at_close_then_car_moves():
    s = Sim(door="open")
    s.pose(0)
    s.beam(True)
    s.dev("door", "closed")                            # 끈이 빔 높이에 걸친 채로 문이 닫힘
    s.pose(0, 0.5)
    assert s.sm.state == MONITORING                    # 아직 서 있음
    out = s.dev("car", "moving")
    assert states(out) == [SLOW_OBSERVE]


def test_beam_only_while_moving_slows_and_observes_until_car_stops():
    s = Sim(car="moving")
    s.pose(0, 0.5)
    out = s.beam(True) + s.beam(False)   # 움직이는 끈이 빔을 잠깐 지나감, 비전은 정상
    assert states(out) == [SLOW_OBSERVE] and s.sm.esp32_state == "warning"
    assert ("notify", "emergency") in cmds(out)
    s.pose(0, 3.0)
    assert s.sm.state == SLOW_OBSERVE                  # 빔이 다시 이어져도 카가 설 때까지 관찰
    out = s.dev("car", "stopped")
    assert states(out) == [MONITORING] and s.sm.esp32_state == "normal"


def test_vision_while_slowing_escalates_to_danger():
    s = Sim(car="moving")
    s.pose(0, 0.5)
    s.beam(True)
    assert s.sm.state == SLOW_OBSERVE
    out = s.pose(3)                                    # 관찰 중 몸이 끌려감
    assert states(out) == [DANGER_MOVING] and s.sm.esp32_state == "danger"


def test_beam_with_vision_first_is_danger():
    s = Sim(car="moving")
    s.pose(3, 0.5)                                     # 비전이 먼저 흐트러짐을 봄 (WARNING)
    out = s.beam(True)
    assert states(out) == [DANGER_MOVING]


def test_danger_held_until_operator_reset():
    s = Sim(car="moving")
    s.pose(3, 0.5)
    s.beam(True)
    s.beam(False)
    # ESP32: 비상정지 → 출발층 복귀 → 문 열림
    for kind, value in (("car", "stopped"), ("rescue", "start"), ("car", "moving"), ("car", "stopped"),
                        ("door", "open"), ("rescue", "done")):
        s.dev(kind, value)
    s.pose(0, 3.0)
    assert s.sm.state == DANGER_MOVING and s.sm.esp32_state == "danger"
    out = s.dev("operator", "reset")                   # 관리자 초기화 → ESP32 에는 danger 가 풀린 것으로 전달
    assert states(out) == [DOOR_OPEN] and s.sm.esp32_state == "normal"


def test_danger_reset_on_door_open_option():
    s = Sim({"state": {"danger_moving_reset": "door_open"}}, car="moving")
    s.pose(3, 0.5)
    s.beam(True)
    s.dev("car", "stopped")
    out = s.dev("door", "open")
    assert states(out) == [DOOR_OPEN]


def test_rescue_failure_is_notified():
    s = Sim(car="moving")
    s.pose(3, 0.5)
    s.beam(True)
    s.dev("car", "stopped")
    out = s.dev("rescue", "failed")
    assert ("notify", "fault") in cmds(out) and s.sm.state == DANGER_MOVING


def test_vision_timeout_is_fault_and_recovers():
    sm = SafetyStateMachine({}, door="closed", car="stopped", start_ts=0.0)
    sm.on_pose(0.1, 0, [])
    out = sm.tick(1.5)                                  # 1.4초 동안 PoseFrame 없음
    assert states(out) == [FAULT] and ("notify", "fault") in cmds(out)
    assert sm.esp32_state == "normal"                   # 고장 시 ESP32 동작은 나중에 정함
    out = sm.on_pose(1.6, 0, [])
    assert states(out) == [MONITORING]


def test_vision_error_status_is_fault():
    s = Sim()
    s.pose(0)
    out = s.pose(0, 1.3, status="error")
    assert FAULT in states(out)


def test_danger_overrides_fault():
    s = Sim(car="moving")
    s.pose(3, 0.5)
    s.dev("fault", "door_sensor")
    assert states(s.beam(True)) == [DANGER_MOVING]


def test_commands_only_on_transition():
    s = Sim()
    first = s.pose(3)
    again = s.pose(3, 1.0)
    assert cmds(first) and not cmds(again)              # 같은 상태에서 명령을 반복하지 않음


def test_pipeline_resets_pose_on_door_open_and_runs_cam03():
    """해석 + 상태 머신: cam03 재생. 이동 중 빔 끊김 → 감속·관찰, 몸이 끌려가면(비전) → 위험."""
    import json
    sys.path.insert(0, os.path.join(_ROOT, "Analysis", "tools"))
    from run_state import run
    from door_common.door_geometry import DoorGeometry
    from door_common.messages import PoseFrame
    from door_common.transport import read_jsonl
    cfg = json.load(open(os.path.join(_ROOT, "Vision", "config", "vision_cam03_leash_drag.json"), encoding="utf-8"))
    rules = json.load(open(os.path.join(_ROOT, "Analysis", "config", "rules.json"), encoding="utf-8"))
    frames = [f for f in read_jsonl(os.path.join(_ROOT, "Analysis", "tests", "data", "cam03_leash_drag.jsonl"))
              if isinstance(f, PoseFrame)]
    events = [[0.0, "door", "open"], [0.8, "door", "closing"], [1.5, "door", "closed"], [2.0, "car", "moving"],
              [5.8, "beam", "broken"], [5.9, "beam", "unbroken"]]
    final, log = run(frames, DoorGeometry.from_config(cfg), rules, events, quiet=True)
    seq = [(round(t, 2), m.state) for t, m in log if isinstance(m, StateChange)]
    assert seq[0][1] == MONITORING
    assert next(t for t, s in seq if s == SLOW_OBSERVE) <= 5.85
    assert next(t for t, s in seq if s == DANGER_MOVING) <= 6.3
    assert final == DANGER_MOVING


# ---------------------------------------------------------------- 빔 래치 (관리자 리셋까지)
def test_beam_latch_survives_unbroken_stop_and_door_open():
    """끈이 빔을 지나가 unbroken 이 돼도, 카가 서도, 문이 열려도 래치는 남는다."""
    s = Sim(car="moving")
    s.pose(0, 0.5)
    s.beam(True)
    s.beam(False)
    assert s.sm.beam_latched
    s.dev("car", "stopped")
    s.dev("door", "open")
    s.pose(0, 5.0)
    assert s.sm.beam_latched and s.sm.state == DOOR_OPEN
    s.dev("door", "closed")
    s.pose(0, 0.5)
    out = s.dev("car", "moving")                       # 리셋 없이 다시 출발 → 바로 감속·관찰
    assert states(out) == [SLOW_OBSERVE]
    ev = next(m for m in out if isinstance(m, StateChange)).evidence
    assert ev["danger"] == ["beam"] and ev["beam"]["latched"] and not ev["beam"]["broken"]


def test_operator_reset_clears_beam_latch_even_without_danger():
    s = Sim(car="moving")
    s.pose(0, 0.5)
    s.beam(True)
    s.beam(False)
    s.dev("car", "stopped")
    assert s.sm.state == MONITORING and s.sm.beam_latched
    s.dev("operator", "reset")
    assert not s.sm.beam_latched
    s.pose(0, 0.5)
    assert states(s.dev("car", "moving")) == []        # 래치가 풀렸으므로 그냥 MONITORING
    assert s.sm.state == MONITORING


def test_operator_reset_while_still_broken_relatches():
    """리셋 순간에도 빔이 끊겨 있으면(끈이 아직 걸려 있음) 바로 다시 래치."""
    s = Sim(car="moving")
    s.pose(3, 0.5)
    s.beam(True)
    assert s.sm.state == DANGER_MOVING
    s.dev("car", "stopped")
    s.dev("operator", "reset")
    assert s.sm.beam_latched


def test_beam_broken_before_settle_latches_once_settled():
    """문이 닫히는 순간부터 끈이 걸쳐 있으면 settle_s 가 지난 뒤 래치 (이벤트가 다시 안 와도)."""
    s = Sim(door="open")
    s.pose(0)
    s.beam(True)
    s.dev("door", "closed")
    assert not s.sm.beam_latched                       # settle_s 전
    s.pose(0, 0.5)
    assert s.sm.beam_latched
    s.beam(False)
    s.pose(0, 0.5)
    assert states(s.dev("car", "moving")) == [SLOW_OBSERVE]


def test_beam_broken_and_cleared_before_settle_is_not_latched():
    s = Sim(door="open")
    s.pose(0)
    s.dev("door", "closed")
    s.beam(True)                                       # 문 닫힘 충격
    s.beam(False)
    s.pose(0, 1.0)
    assert not s.sm.beam_latched


def test_repeated_broken_messages_are_idempotent():
    """UDP 재전송으로 같은 값이 여러 번 와도 상태·명령은 한 번만."""
    s = Sim(car="moving")
    s.pose(0, 0.5)
    first = s.beam(True)
    again = s.beam(True) + s.beam(True)
    assert states(first) == [SLOW_OBSERVE] and not states(again) and not cmds(again)


def test_legacy_two_beam_values_still_work():
    s = Sim(car="moving")
    s.pose(0, 0.5)
    assert states(s.dev("beam", "bottom_blocked")) == [SLOW_OBSERVE]
