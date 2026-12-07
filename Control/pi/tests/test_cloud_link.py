"""cloud_link.to_event 시험 — 어떤 StateChange 를 보내고 무엇을 싣는지.  (Control/pi 에서 python -m pytest -q)"""
import os
import sys

_HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))          # Control/pi
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from door_control.cloud_link import cloud_level, to_event  # noqa: E402
from door_common.messages import ActionCommand, StateChange  # noqa: E402


def sc(prev, state, reason="", ev=None, ts=100.0):
    return StateChange(ts, prev, state, reason, ev or {})


def test_levels_match_esp32_state_plus_fault():
    assert [cloud_level(s) for s in ("DOOR_OPEN", "MONITORING", "WARNING", "SLOW_OBSERVE", "DANGER_MOVING", "FAULT")] \
        == ["normal", "normal", "normal", "warning", "danger", "fault"]


def test_normal_to_normal_not_sent():
    for prev, state in [("DOOR_OPEN", "MONITORING"), ("MONITORING", "DOOR_OPEN"),
                        ("MONITORING", "WARNING"), ("WARNING", "MONITORING")]:     # 비전 단독 경고도 normal
        assert to_event(sc(prev, state), 0, 100) is None, (prev, state)


def test_level_changes_sent():
    cases = [("MONITORING", "SLOW_OBSERVE", "normal", "warning"),
             ("WARNING", "SLOW_OBSERVE", "normal", "warning"),
             ("SLOW_OBSERVE", "DANGER_MOVING", "warning", "danger"),
             ("SLOW_OBSERVE", "MONITORING", "warning", "normal"),
             ("DANGER_MOVING", "DOOR_OPEN", "danger", "normal"),
             ("DOOR_OPEN", "FAULT", "normal", "fault"),
             ("FAULT", "DOOR_OPEN", "fault", "normal")]
    for prev, state, lp, le in cases:
        out = to_event(sc(prev, state), 0, 100)
        assert out is not None and (out["prev"], out["event"]) == (lp, le), (prev, state)


def test_other_messages_ignored():
    assert to_event(ActionCommand(100.0, "notify", "emergency"), 0, 100) is None


def test_event_ts_is_wall_clock_of_change():
    # 상태 변화는 monotonic 98.5초, 지금은 monotonic 100초 = 벽시계 1_800_000_000초 → 1.5초 전
    out = to_event(sc("MONITORING", "SLOW_OBSERVE", ts=98.5), 1_800_000_000.0, 100.0, thing="elevator_pi_01")
    assert out["event_ts"] == 1_799_999_998_500
    assert out["event_id"] == "elevator_pi_01-1799999998500"


def test_payload_fields():
    ev = {"door": "closed", "car": "moving", "danger": ["beam"], "vision_confirm": True, "pose_level": 3}
    out = to_event(sc("SLOW_OBSERVE", "DANGER_MOVING", "beam,vision", ev), 0, 100, floor=2)
    assert out["event"] == "danger" and out["state"] == "DANGER_MOVING" and out["trigger"] == "beam,vision"
    assert out["car"] == {"moving": True, "floor": 2}
    assert out["beam"] == {"broken": True}
    assert out["vision"] == {"pose_level": 3}
    assert out["action"] == "emergency_stop_return"
    assert "device_id" not in out                     # IoT Rule 이 토픽에서 넣는다


def test_leaving_danger_is_emergency_reset():
    # 리셋 순간 비전 경고가 남아 있으면 상태 머신은 WARNING(reason="pose")으로 간다 → 그래도 emergency_reset
    for state, reason in [("DOOR_OPEN", "operator_reset"), ("WARNING", "pose")]:
        out = to_event(sc("DANGER_MOVING", state, reason, {"car": "stopped"}), 0, 100)
        assert out["event"] == "normal" and out["trigger"] == "emergency_reset" and out["action"] == "resume"


def test_status_only_on_change_and_direction():
    from door_control.cloud_link import StatusTracker
    t = StatusTracker()
    args = dict(beam_broken=False, beam_latched=False, esp32_up=True, rescue=None, wall_ms=1)
    a = t.update("MONITORING", "closed", "stopped", 1, **args)
    assert a["dir"] == "stop" and a["level"] == "normal" and a["reset_lock"] is False
    assert t.update("MONITORING", "closed", "stopped", 1, **{**args, "wall_ms": 2}) is None   # 시각만 바뀜 → 안 보냄
    assert t.update("MONITORING", "closed", "moving", 1, **args)["dir"] == "moving"            # 첫 층 지나기 전
    assert t.update("MONITORING", "closed", "moving", 2, **args)["dir"] == "up"
    assert t.update("DANGER_MOVING", "closed", "moving", 1, **args)["dir"] == "down"
    d = t.update("DANGER_MOVING", "open", "stopped", 1, **{**args, "rescue": "done", "beam_latched": True})
    assert d["dir"] == "stop" and d["reset_lock"] is True and d["level"] == "danger" and d["rescue"] == "done"
    assert d["beam"] == {"broken": False, "latched": True}
