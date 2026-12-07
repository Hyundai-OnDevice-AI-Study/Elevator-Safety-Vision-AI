"""clip_recorder 시험 — 앞뒤 구간 자르기 · 솎기 · 업로드 호출 (ffmpeg·AWS 없이).  (Control/pi 에서 python -m pytest -q)"""
import os
import sys

import numpy as np

_HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))          # Control/pi
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from door_control.clip_recorder import ClipRecorder  # noqa: E402
from door_control.cloud_link import StateChange, to_event  # noqa: E402


def make(fps=10, pre_s=2.0, post_s=1.0):
    got = {}

    def encode(frames, fps_, path):
        got["n"], got["fps"] = len(frames), fps_
        open(path, "wb").write(b"x")

    uploads = []
    rec = ClipRecorder(upload=lambda path, key: uploads.append(key), encode=encode, verbose=False,
                       fps=fps, pre_s=pre_s, post_s=post_s)
    return rec, got, uploads


def feed(rec, t0, t1, cam_fps=30, key=None, at=None):
    img = np.zeros((480, 1280, 3), np.uint8)
    for i in range(int(t0 * cam_fps), int(t1 * cam_fps)):
        t = i / cam_fps
        rec.add_frame(img, t)
        if key and at is not None and abs(t - at) < 1e-9:
            rec.trigger(key, t)


def test_window_and_decimation():
    rec, got, uploads = make()
    feed(rec, 0.0, 10.0, key="clips/a.mp4", at=5.0)
    rec.close()
    assert uploads == ["clips/a.jpg", "clips/a.mp4"]                 # 사진 먼저, 영상 다음
    assert got["fps"] == 10 and 29 <= got["n"] <= 31       # 앞 2초 + 뒤 1초, 30fps → 10fps
    assert rec.buf[-1][1][:2] == b"\xff\xd8"                # JPEG 로 들고 있음


def test_waits_for_post_window():
    rec, got, uploads = make()
    feed(rec, 0.0, 5.5, key="k", at=5.0)
    assert rec.pending                                     # 뒤 1초가 아직 안 지남
    feed(rec, 5.5, 6.5)
    rec.close()
    assert uploads == ["k.jpg", "k"] and not rec.pending


def test_resized_to_width():
    rec, _, _ = make()
    feed(rec, 0.0, 0.2)
    import cv2
    img = cv2.imdecode(np.frombuffer(rec.buf[-1][1], np.uint8), cv2.IMREAD_COLOR)
    assert img.shape[1] == 640
    rec.close()


def test_danger_event_has_clip_key():
    msg = StateChange(100.0, "SLOW_OBSERVE", "DANGER_MOVING", "beam,vision", {"car": "moving"})
    out = to_event(msg, 1_796_345_379.78, 100.0, thing="elevator_pi_01")
    assert out["clip_key"] == "clips/elevator_pi_01/2026/12/04/elevator_pi_01-1796345379780.mp4"
    warn = to_event(StateChange(100.0, "MONITORING", "SLOW_OBSERVE", "beam", {}), 0, 100)
    assert "clip_key" not in warn
