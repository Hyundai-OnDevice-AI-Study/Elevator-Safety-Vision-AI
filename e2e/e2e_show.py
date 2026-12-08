"""데모 영상 (--show) — 실행 중에는 기록만 하고, 시험이 모두 끝난 뒤 오버레이 영상을 만든다.

실행 중 (안전 루프 안, 프레임당 리스트 append 한 번)
  DemoLog 에 자세 결과(프레임 번호·뼈대·수준), 상태 스냅숏(상태·층·방향·문·카·빔·복귀), 이벤트를 모은다.
  영상을 다시 디코딩하거나 화면에 그리지 않으므로 비전 처리 fps 를 빼앗지 않는다.
  시험이 끝나면 <결과 폴더>/demo/<영상>.json 으로 저장한다.

끝난 뒤 (render)
  <결과 폴더>/demo/<영상>.mp4  CCTV 영상 + 뼈대(그 프레임의 자세 결과) + 상태 띠 + 키트 상태.
                               영상 시작 1초 전부터 실제 시간과 같은 길이 (키트를 찍은 영상과 맞추기 쉽게)
  <결과 폴더>/demo/<영상>.srt  상태 전이 한글 자막 (mp4 와 같은 시각 기준)
  화면 글자는 영어다 (OpenCV 기본 글꼴에 한글이 없음).

다시 만들기:  python e2e/e2e_show.py out/eval/<결과 폴더> [--width 960]
"""
from __future__ import annotations

import argparse
import bisect
import glob
import json
import os
import sys
from typing import Any, Dict, List, Optional

BANNER = {   # 상태 → (화면 글자, BGR 색)
    "DOOR_OPEN": ("DOOR OPEN", (150, 150, 150)),
    "MONITORING": ("NORMAL", (80, 190, 80)),
    "WARNING": ("WARNING", (0, 200, 255)),
    "SLOW_OBSERVE": ("SLOW DOWN - BEAM", (0, 140, 255)),
    "DANGER_MOVING": ("DANGER - EMERGENCY STOP", (0, 0, 230)),
    "FAULT": ("FAULT", (200, 80, 160)),
}
LEVEL_COLORS = {0: (80, 200, 80), 1: (0, 200, 255), 2: (0, 140, 255), 3: (0, 0, 255)}
STATE_KO = {"DOOR_OPEN": "문 열림", "MONITORING": "정상 감시", "WARNING": "주의 (자세 경고)",
            "SLOW_OBSERVE": "빔 끊김 → 감속", "DANGER_MOVING": "끼임 확인 → 긴급 정지", "FAULT": "고장"}
REASON_KO = {"beam": "빔", "vision": "비전 확인", "lean": "문에 기댐", "pet": "반려동물"}
LOG_FMT = {"state": "STATE  {}", "st_tx": "Pi -> ESP32  st={}", "esp32_rx": "ESP32 -> Pi  {}",
           "cloud": "AWS  event {}", "departed": "car departed {}", "depart_cmd": "depart {}"}
LOG_KINDS = tuple(LOG_FMT)
PRE_S = 1.0                    # 영상 시작 전 녹화 (초)


# ====================================================================== 실행 중 기록
class DemoLog:
    """안전 루프에서 부른다. 값만 모아 두고 저장은 시험이 끝난 뒤."""

    def __init__(self, video: str, name: str):
        self.video, self.name = video, name
        self.t0: Optional[float] = None
        self.poses: List[tuple] = []           # (frame_id, PoseFrame, level)
        self.states: List[tuple] = []          # (t, snapshot)
        self.events: List[tuple] = []          # (t, kind, detail)
        self._last: Optional[dict] = None

    def start(self, t0: float) -> None:
        self.t0 = t0

    def pose(self, pf, level: int) -> None:
        if pf.frame_id >= 0:
            self.poses.append((pf.frame_id, pf, level))

    def state(self, t: float, snap: dict) -> None:
        if snap != self._last:
            self._last = snap
            self.states.append((t, snap))

    def event(self, t: float, kind: str, detail: str) -> None:
        if kind in LOG_KINDS:
            self.events.append((t, kind, detail))

    def save(self, out_dir: str, t_end: float) -> Optional[str]:
        if self.t0 is None:
            return None
        os.makedirs(out_dir, exist_ok=True)
        t0 = self.t0
        d = {"video": self.video, "name": self.name, "t_end": t_end - t0,
             "poses": [[fid, lvl, [[round(v, 4) for kp in p.keypoints for v in kp] for p in pf.persons]]
                       for fid, pf, lvl in self.poses],
             "states": [[round(t - t0, 4), s] for t, s in self.states],
             "events": [[round(t - t0, 4), k, v] for t, k, v in self.events]}
        path, n = os.path.join(out_dir, f"{self.name}.json"), 2
        while os.path.exists(path):                        # --repeat: 같은 영상은 __2, __3 …
            path, n = os.path.join(out_dir, f"{self.name}__{n}.json"), n + 1
        with open(path, "w", encoding="utf-8") as f:
            json.dump(d, f, ensure_ascii=False, separators=(",", ":"))
        return path


# ====================================================================== 자막
def log_line(kind: str, detail: str) -> str:
    if kind == "state":
        d, _, why = detail.partition("|")
        detail = d.replace("->", " -> ") + (f"  ({why})" if why else "")
    return LOG_FMT.get(kind, kind + " {}").format(detail)


def srt_lines(evs: List[tuple], t_start: float, t_end: float) -> str:
    """(t, kind, detail) 중 자막으로 쓸 것 → SRT (t_start 가 0초). 다음 자막 전까지 (최대 3 s) 보인다."""
    raw = []
    for t, kind, detail in evs:
        if kind == "state":
            _, _, new = detail.partition("->")
            reason = detail.split("|", 1)[1] if "|" in detail else ""
            new = new.split("|")[0]
            if new == "DOOR_OPEN":                          # 문 열림은 ESP32 보고(door=open)로 쓴다
                if "operator_reset" in reason:
                    raw.append((t, "관리자 리셋"))
                continue
            why = ", ".join(REASON_KO.get(x, x) for x in reason.split(",") if x) if reason else ""
            raw.append((t, STATE_KO.get(new, new) + (f" ({why})" if why and new != "MONITORING" else "")))
        elif kind == "departed":
            raw.append((t, "출발"))
        elif kind == "esp32_rx" and detail in ("rescue=start", "rescue=done", "car=stopped", "door=open"):
            raw.append((t, {"rescue=start": "출발층으로 복귀", "rescue=done": "복귀 완료 (관리자 리셋 대기)",
                            "car=stopped": "카 정지", "door=open": "문 열림"}[detail]))
    raw.sort(key=lambda s: s[0])
    subs: List[tuple] = []
    for t, s in raw:                                        # 0.3 s 안에 겹치면 한 줄로 (예: 긴급 정지 · 카 정지)
        if subs and t - subs[-1][0] < 0.3:
            if s not in subs[-1][1]:
                subs[-1] = (subs[-1][0], subs[-1][1] + " · " + s)
        else:
            subs.append((t, s))
    out = []
    ts = lambda x: "%02d:%02d:%02d,%03d" % (x // 3600, x % 3600 // 60, x % 60, round((x - int(x)) * 1000) % 1000)
    for i, (t, s) in enumerate(subs):
        a = max(0.0, t - t_start)
        nxt = subs[i + 1][0] - t_start if i + 1 < len(subs) else t_end - t_start
        b = max(a + 0.5, min(nxt, a + 3.0))
        out += [str(i + 1), f"{ts(a)} --> {ts(b)}", s, ""]
    return "\n".join(out)


def banner_text(st: Dict[str, Any]) -> tuple:
    state = st.get("state", "MONITORING")
    label, col = BANNER.get(state, (state, (200, 200, 200)))
    if state == "DANGER_MOVING":
        r = st.get("rescue")
        if r == "start":
            label = "DANGER - RETURNING TO START FLOOR"
        elif r in ("done", "failed"):
            label = "DANGER - LOCKED (ADMIN RESET)"
    return label, col


# ====================================================================== 끝난 뒤 영상 만들기
def render(log_path: str, cfg: dict, width: int = 960) -> str:
    import cv2
    import numpy as np
    from door_common.door_geometry import DoorGeometry
    from door_common.keypoints import SKELETON

    d = json.load(open(log_path, encoding="utf-8"))
    out_dir = os.path.dirname(log_path)
    base = os.path.splitext(os.path.basename(log_path))[0]
    door = DoorGeometry.from_config(cfg)
    cap = cv2.VideoCapture(d["video"])
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    ok, frame = cap.read()
    if not ok:
        raise RuntimeError(f"영상을 열 수 없습니다: {d['video']}")
    idx = 0
    vh, vw = frame.shape[:2]
    VH = int(vh * width / vw)
    TOP, BOT = 64, 150
    H, W = TOP + VH + BOT, width
    mp4 = os.path.join(out_dir, f"{base}.mp4")
    writer = cv2.VideoWriter(mp4, cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))

    poses = d["poses"]                                    # [frame_id, level, [flat kpts per person]]
    pose_ids = [p[0] for p in poses]
    states = d["states"]
    state_ts = [s[0] for s in states]
    events = d["events"]
    t_end = d["t_end"]
    video_done = False

    def put(img, s, org, sc, col, th=1):
        cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, sc, (0, 0, 0), th + 3, cv2.LINE_AA)
        cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, sc, col, th, cv2.LINE_AA)

    n_out = int((t_end + PRE_S) * fps) + 1
    for k in range(n_out):
        t = k / fps - PRE_S                                # 영상 시작(t0) 기준 시각
        want = int(t * fps) if t >= 0 else 0               # 가상 카메라와 같은 프레임
        while not video_done and idx < want:
            ok, f2 = cap.read()
            if not ok:
                video_done = True
                break
            frame, idx = f2, idx + 1
        vis = cv2.resize(frame, (W, VH))
        P = lambda xy: (int(xy[0] * W), int(xy[1] * VH))
        cv2.line(vis, P(door.p1), P(door.p2), (255, 0, 255), 2)
        # 뼈대: 이 프레임 또는 그 앞에서 가장 가까운 처리된 프레임 (비전이 버린 프레임은 앞 결과)
        j = bisect.bisect_right(pose_ids, idx) - 1
        level = 0
        if j >= 0 and not video_done and t >= 0 and idx - pose_ids[j] < fps * 0.5:
            _, level, persons = poses[j]
            col = LEVEL_COLORS.get(level, (255, 255, 255))
            for flat in persons:
                kp = [flat[i:i + 3] for i in range(0, len(flat), 3)]
                for a, b in SKELETON:
                    if kp[a][2] >= 0.35 and kp[b][2] >= 0.35:
                        cv2.line(vis, P(kp[a]), P(kp[b]), col, 3, cv2.LINE_AA)
                for x, y, c in kp:
                    if c >= 0.35:
                        cv2.circle(vis, P((x, y)), 3, (255, 255, 255), -1)
        img = np.zeros((H, W, 3), np.uint8)
        img[TOP:TOP + VH] = vis
        # 상태: 그 시각에 시스템이 실제로 가졌던 상태 (키트와 같은 시각)
        i = bisect.bisect_right(state_ts, t) - 1
        st = states[i][1] if i >= 0 else {"state": "MONITORING"}
        label, bcol = banner_text(st)
        cv2.rectangle(img, (0, 0), (W, TOP), bcol, -1)
        put(img, label, (16, 44), 1.1, (255, 255, 255), 2)
        put(img, f"t={max(t, 0.0):5.1f}s", (W - 150, 44), 0.7, (255, 255, 255), 2)
        y = TOP + VH
        fl = st.get("floor")
        arrow = {"up": "UP", "down": "DOWN", "moving": "MOVING"}.get(st.get("dir"), "STOP")
        put(img, f"FLOOR {fl if fl is not None else '-'}  {arrow}", (16, y + 34), 0.9, (255, 255, 255), 2)
        put(img, f"door {st.get('door') or '-'}   car {st.get('car') or '-'}   ESP32 st={st.get('st', '-')}",
            (16, y + 64), 0.55, (220, 220, 220))
        bc = (0, 0, 255) if st.get("beam") else (0, 140, 255) if st.get("latched") else (90, 90, 90)
        cv2.circle(img, (W - 210, y + 28), 12, bc, -1)
        put(img, "BEAM " + ("BROKEN" if st.get("beam") else "LATCHED" if st.get("latched") else "ok"),
            (W - 190, y + 35), 0.6, (230, 230, 230))
        put(img, f"pose L{level}", (W - 190, y + 64), 0.55, LEVEL_COLORS.get(level, (200, 200, 200)))
        recent = [e for e in events if e[0] <= t][-3:]
        for n, (te, kind, detail) in enumerate(recent):
            put(img, f"{te:6.2f}s  {log_line(kind, detail)}"[:90], (16, y + 92 + 20 * n), 0.45, (190, 190, 190))
        writer.write(img)
    writer.release()
    cap.release()
    with open(os.path.join(out_dir, f"{base}.srt"), "w", encoding="utf-8") as f:
        f.write(srt_lines([tuple(e) for e in events], -PRE_S, t_end))
    return mp4


def render_dir(run_dir: str, width: int = 960, log=print) -> List[str]:
    """결과 폴더의 demo/*.json 을 모두 영상으로."""
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    for p in ("common", "Vision", ""):
        if os.path.join(root, p) not in sys.path:
            sys.path.insert(0, os.path.join(root, p))
    import check_videos
    out = []
    for p in sorted(glob.glob(os.path.join(run_dir, "demo", "*.json"))):
        name = os.path.splitext(os.path.basename(p))[0].rsplit("__", 1)[0]
        cfg = json.load(open(check_videos.choose_config(name), encoding="utf-8"))
        out.append(render(p, cfg, width))
        log(f"데모 영상: {os.path.relpath(out[-1], root)}")
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="--show 로 기록한 결과로 데모 영상(mp4·srt) 만들기")
    ap.add_argument("run_dir", help="결과 폴더 (out/eval/<시각>_hw 등)")
    ap.add_argument("--width", type=int, default=960)
    a = ap.parse_args()
    render_dir(a.run_dir, a.width)
