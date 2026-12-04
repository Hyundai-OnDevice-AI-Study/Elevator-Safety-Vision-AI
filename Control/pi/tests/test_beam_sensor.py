"""빔 센서 송신 시험: 디바운스 · 변화 즉시 전송 · 주기 재전송 · UDP 왕복.  (Control/pi 에서 python -m pytest -q)"""
import os
import sys

_HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))          # Control/pi
_ROOT = os.path.dirname(os.path.dirname(_HERE))
for _d in (_HERE, os.path.join(_ROOT, "common")):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from door_control.beam_sensor import BeamSensor  # noqa: E402
from door_common.messages import DeviceEvent  # noqa: E402


def make(debounce=0.02, resend=0.5):
    raw = {"broken": False}
    sent = []
    s = BeamSensor(lambda: raw["broken"], sent.append, debounce, resend)
    return s, raw, sent


def test_debounce_and_change_sent_immediately():
    s, raw, sent = make()
    s.step(0.0)
    s.step(0.03)                                       # 첫 값 확정 → unbroken 전송
    assert [m.value for m in sent] == ["unbroken"]
    raw["broken"] = True
    s.step(0.04)
    raw["broken"] = False                              # 10 ms 튐 → 무시
    s.step(0.05)
    s.step(0.08)
    assert [m.value for m in sent] == ["unbroken"]
    raw["broken"] = True
    s.step(0.10)
    assert s.step(0.125) == "broken"
    assert sent[-1].kind == "beam" and sent[-1].value == "broken"


def test_periodic_resend():
    s, raw, sent = make(resend=0.5)
    for k in range(0, 200):                            # 2초
        s.step(k * 0.01)
    assert 4 <= len(sent) <= 5 and all(m.value == "unbroken" for m in sent)


def test_udp_round_trip():
    from door_common.transport import UdpPublisher, UdpSubscriber
    sub = UdpSubscriber("127.0.0.1", 0)
    port = sub.sock.getsockname()[1]
    pub = UdpPublisher("127.0.0.1", port)
    pub.publish(DeviceEvent(1.0, "beam", "broken"))
    got = sub.poll(timeout=1.0)
    assert len(got) == 1 and isinstance(got[0], DeviceEvent) and got[0].value == "broken"
