"""바닥 보정 확인 — 영상 위에 사람마다 '문까지 바닥 거리(m)'와 위에서 본 위치를 그려 준다.

calibrate_floor.py 로 보정한 뒤, 사람이 움직이는 영상으로 돌려 본다.
사람마다 뼈대(같은 색), 발 위치(점), 문까지 바닥 거리(m)를 그린다. 판정(위험 수준)은 하지 않는다.
  python Vision/tools/check_floor.py --video ..\\노말영상실험\\1.MOV --config ..\\노말영상실험\\1.json

맞게 보정됐으면
  - 문 쪽으로 걸어가면 숫자가 줄어들고, 문에서 멀어지면 늘어난다
  - 문과 나란히 옆으로 걸으면 숫자가 거의 그대로다 (예전 문틈 선 방식은 여기서 틀렸다)
  - 문턱에 서면 0 근처, 뒷벽에 서면 --size 의 DEPTH 근처
  - 오른쪽 위 미니맵(위에서 본 바닥)의 점이 실제 움직임과 같은 방향으로 움직인다

키: space 정지/재생, q 종료.  --save out.mp4 로 저장만 할 수도 있다 (창 없이).
"""

import argparse
import json
import os
import sys

import cv2
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
sys.path.insert(0, os.path.join(ROOT, "common"))
sys.path.insert(0, os.path.join(ROOT, "Vision"))
from door_common.door_geometry import floor_point  # noqa: E402
from door_common.floor_geometry import FloorGeometry  # noqa: E402
from door_vision.pose_estimator import PoseEstimator  # noqa: E402
from door_vision.tracker import IouTracker  # noqa: E402

SKELETON = [(5, 6), (5, 7), (7, 9), (6, 8), (8, 10), (5, 11), (6, 12), (11, 12),
            (11, 13), (13, 15), (12, 14), (14, 16), (0, 5), (0, 6)]
COLORS = [(0, 255, 0), (255, 128, 0), (0, 200, 255), (255, 0, 255), (0, 0, 255), (255, 255, 0)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", required=True)
    ap.add_argument("--config", required=True)
    ap.add_argument("--model", default=os.path.join(ROOT, "Vision", "models", "yolo11n-pose_320_int8_static.onnx"))
    ap.add_argument("--height", type=int, default=800, help="창 높이(px)")
    ap.add_argument("--save", help="결과를 mp4 로 저장 (창을 띄우지 않음)")
    ap.add_argument("--no-skeleton", action="store_true", help="뼈대를 그리지 않음")
    a = ap.parse_args()

    with open(a.config, encoding="utf-8") as f:
        cfg = json.load(f)
    fg = FloorGeometry.from_config(cfg)
    if fg is None:
        raise SystemExit("설정에 floor 보정이 없습니다. calibrate_floor.py 를 먼저 하세요.")
    vc = cfg.get("vision", {})
    pose = PoseEstimator(a.model, None, vc.get("conf_thr", 0.4), vc.get("iou_thr", 0.5), max(vc.get("max_persons", 5), 8), 4)
    tracker = IouTracker()
    print(f"side = {fg.side_view_score():.2f} (1=측면, 0=정면),  바닥 {fg.width} x {fg.depth} m")

    cap = cv2.VideoCapture(a.video)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    writer, paused, trails = None, False, {}
    while True:
        if not paused:
            ok, frame = cap.read()
            if not ok:
                break
            if frame.shape[0] > a.height:
                s = a.height / frame.shape[0]
                frame = cv2.resize(frame, (int(frame.shape[1] * s), a.height))
            h, w = frame.shape[:2]
            P = lambda p: (int(p[0] * w), int(p[1] * h))
            vis = frame.copy()
            for x in np.arange(0, fg.width + 1e-6, 0.25):          # 바닥 격자
                cv2.line(vis, P(fg.to_image((x, 0))), P(fg.to_image((x, fg.depth))), (0, 120, 0), 1)
            for y in np.arange(0, fg.depth + 1e-6, 0.25):
                cv2.line(vis, P(fg.to_image((0, y))), P(fg.to_image((fg.width, y))), (0, 120, 0), 1)
            cv2.line(vis, P(fg.sill[0]), P(fg.sill[1]), (0, 0, 255), 3)

            raw = pose(frame)
            ids = tracker.update([r.bbox for r in raw])
            sc = min(140, 0.3 * w) / max(fg.width, fg.depth)       # 미니맵
            mw, mh = int(fg.width * sc), int(fg.depth * sc)
            mx, my = w - mw - 12, 12
            cv2.rectangle(vis, (mx - 4, my - 4), (mx + mw + 4, my + mh + 4), (0, 0, 0), -1)
            cv2.rectangle(vis, (mx, my), (mx + mw, my + mh), (255, 200, 0), 1)
            M = lambda q: (int(mx + q[0] * sc), int(my + q[1] * sc))
            cv2.line(vis, M(fg.sill_f[0]), M(fg.sill_f[1]), (0, 0, 255), 3)
            for tid, r in zip(ids, raw):
                fp = floor_point(r.kpts.tolist())
                if fp is None:
                    continue
                c = COLORS[int(tid) % len(COLORS)]
                kp = r.kpts
                if not a.no_skeleton:                              # 뼈대 (신뢰도 0.35 이상 관절만)
                    for i, j in SKELETON:
                        if kp[i, 2] >= 0.35 and kp[j, 2] >= 0.35:
                            cv2.line(vis, P(kp[i]), P(kp[j]), c, 2)
                    for x_, y_, cf in kp:
                        if cf >= 0.35:
                            cv2.circle(vis, P((x_, y_)), 3, (255, 255, 255), -1)
                d = fg.door_distance(fp)
                q = fg.to_floor(fp)
                trails.setdefault(tid, []).append(q)
                trails[tid] = trails[tid][-int(fps * 2):]          # 최근 2초 궤적
                cv2.circle(vis, P(fp), 6, c, -1)
                txt = f"id{tid} {d:+.2f}m"
                cv2.putText(vis, txt, (P(fp)[0] + 8, P(fp)[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
                cv2.putText(vis, txt, (P(fp)[0] + 8, P(fp)[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2)
                pts = [M(t) for t in trails[tid]]
                for p0, p1 in zip(pts, pts[1:]):
                    cv2.line(vis, p0, p1, c, 1)
                cv2.circle(vis, M(q), 4, c, -1)
            t = cap.get(cv2.CAP_PROP_POS_FRAMES) / fps
            cv2.putText(vis, f"{t:5.2f}s  side {fg.side_view_score():.2f}", (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            if a.save:
                if writer is None:
                    writer = cv2.VideoWriter(a.save, cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
                writer.write(vis)
                continue
        cv2.imshow("floor check  (space: pause  q: quit)", vis)
        k = cv2.waitKey(int(1000 / fps)) & 0xFF
        if k == ord(" "):
            paused = not paused
        elif k in (ord("q"), 27):
            break
    if writer is not None:
        writer.release()
        print(f"저장: {a.save}")
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
