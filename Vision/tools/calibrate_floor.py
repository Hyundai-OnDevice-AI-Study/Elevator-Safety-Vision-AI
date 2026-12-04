"""바닥 보정 도구 — 화면에서 문턱 2점 + 바닥 모서리 4점을 찍어 vision*.json 의 "floor" 에 저장.

카메라 각도와 상관없이 '문까지 실제 바닥 거리'를 재려고 쓴다 (common/door_common/floor_geometry.py).
카메라를 달거나 옮겼을 때 한 번만 하면 된다. 사람이 없는 프레임에서 찍는 게 좋다.

  python Vision/tools/calibrate_floor.py --video Vision/videos/leash/cam03_leash_drag.mp4 --config Vision/config/vision_normal.json
  python Vision/tools/calibrate_floor.py --image start.png --config my.json --size 1.6 1.5
  (확인만)  python Vision/tools/calibrate_floor.py --check --video 새영상.mp4 --config my.json

클릭 순서 (화면 정규화 좌표로 저장)
  ① 문턱 한쪽 끝        ② 문턱 다른 쪽 끝
  ③ 바닥 모서리: 문 벽, ① 쪽      ④ 바닥 모서리: 문 벽, ② 쪽
  ⑤ 바닥 모서리: 뒷벽, ④ 쪽       ⑥ 바닥 모서리: 뒷벽, ③ 쪽
  (③→④→⑤→⑥ 은 바닥 둘레를 한 바퀴 도는 순서. 모서리가 사람·손잡이에 가려도 '있을 자리'를 찍으면 된다)

키
  u / Backspace : 마지막 점 되돌리기      g : 바닥 격자 보기 켜기/끄기
  f / b : 30프레임 앞/뒤 (빈 엘리베이터 프레임 찾기, --video 일 때)
  Enter 또는 s : 저장 (+ _floor.png 미리보기, _floor_ref.png 기준 화면)      q / ESC : 저장하지 않고 끝내기
  (키가 안 먹으면 한/영 키로 영어 입력 상태로 바꾼다. Enter·Backspace·ESC 는 한글 상태에서도 된다)

창 크기
  --height / --width : 창 최대 크기(px). 기본 800 x 1200. 노트북 화면이면 --height 650 정도
  --pad 0.15         : 이미지 둘레 회색 여백. 바닥 모서리가 화면 밖이면 여백에 '있을 자리'를 찍는다
  창 모서리를 마우스로 끌어서 크기를 바꿔도 클릭 좌표는 맞게 들어간다

화면 위 'side' 값 = 카메라가 문을 얼마나 옆에서 보는지 (1 = 측면, 0 = 정면).
0.5 보다 낮으면 문틈 선 기준 판단(지금 규칙)이 옆걸음을 문 쪽 이동으로 오해하기 쉬운 카메라다.
"""

import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "common"))
from door_common.floor_geometry import FloorGeometry  # noqa: E402

STEPS = ["문턱 끝 ①", "문턱 끝 ②", "바닥 모서리 ③ (문 벽, ① 쪽)", "바닥 모서리 ④ (문 벽, ② 쪽)",
         "바닥 모서리 ⑤ (뒷벽, ④ 쪽)", "바닥 모서리 ⑥ (뒷벽, ③ 쪽)"]
HINT = ["click: door SILL end 1", "click: door SILL end 2", "click: floor corner A (door wall, near 1)",
        "click: floor corner B (door wall, near 2)", "click: floor corner C (back wall, near B)",
        "click: floor corner D (back wall, near A)"]
GRID_M = 0.25


def imwrite(path, img):
    """한글 경로에서도 저장. cv2.imwrite 는 Windows 한글 경로에서 실패해도 오류 없이 False 만 돌려준다."""
    ok, buf = cv2.imencode(os.path.splitext(path)[1] or ".png", img)
    if not ok:
        raise SystemExit(f"그림을 만들 수 없습니다: {path}")
    buf.tofile(path)


def imread(path):
    """한글 경로에서도 읽기."""
    try:
        return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)
    except (FileNotFoundError, OSError):
        return None


def read_frame(a, idx):
    if a.image:
        img = imread(a.image)
        if img is None:
            raise SystemExit(f"이미지를 읽을 수 없습니다: {a.image}")
        return img
    cap = cv2.VideoCapture(a.video)
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) or 1
    cap.set(cv2.CAP_PROP_POS_FRAMES, max(0, min(idx, n - 1)))
    ok, img = cap.read()
    cap.release()
    if not ok:
        raise SystemExit("프레임을 읽을 수 없습니다")
    return img


def fit(img, height, width=None):
    """창에 들어가게 줄인다. 높이·너비 둘 다 넘지 않게 (비율 유지)."""
    s = min(1.0, height / img.shape[0], (width / img.shape[1]) if width else 1.0)
    if s < 1.0:
        img = cv2.resize(img, (int(img.shape[1] * s), int(img.shape[0] * s)))
    return img


class Canvas:
    """이미지 둘레에 여백(pad)을 붙인 화면. 화면 밖에 있는 바닥 모서리도 찍을 수 있게.

    좌표는 언제나 '원래 이미지 기준 정규화'(0~1, 여백 쪽은 0 미만·1 초과)로 주고받는다.
    """

    def __init__(self, img, pad):
        self.img = img
        self.h, self.w = img.shape[:2]
        self.px, self.py = int(self.w * pad), int(self.h * pad)

    def frame(self, vis):
        return cv2.copyMakeBorder(vis, self.py, self.py, self.px, self.px, cv2.BORDER_CONSTANT, value=(40, 40, 40))

    def to_norm(self, x, y):
        return round((x - self.px) / self.w, 4), round((y - self.py) / self.h, 4)


def draw(img, pts, size, grid=True, pad=0.0, dot=6):
    cv = Canvas(img, pad)
    ih, iw = img.shape[:2]                           # 이미지 크기 (점 좌표 변환용, 아래 h·w 와 따로 둔다)
    P = lambda p: (int(round(p[0] * iw)) + cv.px, int(round(p[1] * ih)) + cv.py)
    vis = cv.frame(img)
    h, w = vis.shape[:2]                             # 아래 글자·미니맵은 여백 포함 화면 기준
    fg = None
    if len(pts) == 6:
        fg = FloorGeometry(tuple(pts[2:6]), tuple(pts[:2]), size[0], size[1])
        if grid:                                     # 바닥 격자 (0.25 m 간격) — 바닥 무늬와 맞으면 보정이 맞은 것
            for x in np.arange(0, size[0] + 1e-6, GRID_M):
                cv2.line(vis, P(fg.to_image((x, 0))), P(fg.to_image((x, size[1]))), (0, 200, 0), 1)
            for y in np.arange(0, size[1] + 1e-6, GRID_M):
                cv2.line(vis, P(fg.to_image((0, y))), P(fg.to_image((size[0], y))), (0, 200, 0), 1)
            for y in (0.3, 0.6):                     # 문턱에서 30, 60 cm 선
                a, b = fg.sill_f
                n = np.array([-(b - a)[1], (b - a)[0]])
                n = n / (np.linalg.norm(n) + 1e-9)
                if np.dot(n, np.array(size) / 2 - a) < 0:
                    n = -n
                cv2.line(vis, P(fg.to_image(a + n * y)), P(fg.to_image(b + n * y)), (0, 255, 255), 1)
    if fg is not None:                               # 오른쪽 위: 위에서 본 바닥 미니맵
        sc = min(120, 0.25 * w) / max(size)          # 창이 좁으면 미니맵도 작게
        mw, mh = int(size[0] * sc), int(size[1] * sc)
        x0, y0 = w - mw - 12, 40
        cv2.rectangle(vis, (x0 - 4, y0 - 4), (x0 + mw + 4, y0 + mh + 4), (0, 0, 0), -1)
        cv2.rectangle(vis, (x0, y0), (x0 + mw, y0 + mh), (255, 200, 0), 1)
        a, b = fg.sill_f
        M = lambda q: (int(x0 + q[0] * sc), int(y0 + q[1] * sc))
        cv2.line(vis, M(a), M(b), (0, 0, 255), 3)
        s = fg.side_view_score()
        txt = f"side {s:.2f}" + ("  FRONT view" if s < 0.5 else "  side view")
        cv2.putText(vis, txt, (10, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(vis, txt, (10, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255) if s >= 0.5 else (0, 140, 255), 2)
    # 점·선은 미니맵 위에 그려서 가려지지 않게
    if len(pts) >= 4:
        cv2.polylines(vis, [np.array([P(p) for p in pts[2:]], np.int32)], len(pts) == 6, (255, 200, 0), 2)
    if len(pts) >= 2:
        cv2.line(vis, P(pts[0]), P(pts[1]), (0, 0, 255), 3 if dot >= 4 else 1)
    for i, p in enumerate(pts):
        c = (0, 0, 255) if i < 2 else (255, 200, 0)
        if dot >= 4:
            cv2.circle(vis, P(p), dot, c, -1)
        else:  # 작은 점: 속이 빈 원 + 가운데 1px 점이라 찍은 위치가 가려지지 않음
            cv2.circle(vis, P(p), dot + 2, c, 1)
            cv2.circle(vis, P(p), 0, c, -1)
        cv2.putText(vis, str(i + 1), (P(p)[0] + dot + 3, P(p)[1] - dot - 3), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6 if dot >= 4 else 0.45, c, 2 if dot >= 4 else 1)
    return vis, fg


def save(a, img, pts, size):
    with open(a.config, encoding="utf-8") as f:
        cfg = json.load(f)
    base = os.path.splitext(a.config)[0]
    ref = base + "_floor_ref.png"
    cfg["floor"] = {"corners": [list(p) for p in pts[2:6]], "sill": [list(p) for p in pts[:2]],
                    "size_m": [size[0], size[1]], "ref_image": os.path.basename(ref)}
    with open(a.config, "w", encoding="utf-8") as f:
        json.dump(cfg, f, ensure_ascii=False, indent=2)
    vis, fg = draw(img, pts, size, pad=a.pad, dot=a.dot)
    imwrite(base + "_floor.png", vis)
    imwrite(ref, img)
    print(f"\n저장 완료: {a.config}")
    print(f"  미리보기 {base}_floor.png, 기준 화면 {ref}")
    print(f"  측면 정도 side = {fg.side_view_score():.2f}  (1=측면, 0=정면)")


def check(a, size_unused):
    """기준 화면과 지금 화면을 비교해 카메라가 움직였는지 본다."""
    with open(a.config, encoding="utf-8") as f:
        cfg = json.load(f)
    fl = cfg.get("floor")
    if not fl:
        raise SystemExit("이 설정에는 floor 보정이 없습니다. 먼저 보정하세요.")
    ref = imread(os.path.join(os.path.dirname(a.config), fl.get("ref_image", "")))
    if ref is None:
        raise SystemExit("기준 화면(_floor_ref.png)을 찾을 수 없습니다")
    cur = fit(read_frame(a, a.frame), ref.shape[0])
    if cur.shape[:2] != ref.shape[:2]:
        cur = cv2.resize(cur, (ref.shape[1], ref.shape[0]))
    g = lambda im: cv2.GaussianBlur(cv2.cvtColor(cv2.resize(im, (320, int(320 * im.shape[0] / im.shape[1]))),
                                                 cv2.COLOR_BGR2GRAY).astype(np.float32), (5, 5), 0)
    r, c = g(ref), g(cur)
    (dx, dy), resp = cv2.phaseCorrelate(r, c)
    shift = (dx ** 2 + dy ** 2) ** 0.5 / r.shape[1]          # 화면 폭 대비 이동량
    edge = lambda im: cv2.Canny(im.astype(np.uint8), 50, 150) > 0
    er, ec = edge(r), edge(c)
    overlap = (er & cv2.dilate(ec.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)).sum() / max(er.sum(), 1)
    moved = shift > 0.02 or overlap < 0.5
    print(f"이동량 {shift * 100:.1f}% (화면 폭 기준), 윤곽 일치 {overlap * 100:.0f}%  →  "
          + ("카메라가 움직인 것 같습니다. 다시 보정하세요." if moved else "보정 그대로 써도 됩니다."))
    return 1 if moved else 0


def main():
    ap = argparse.ArgumentParser()
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--video")
    src.add_argument("--image")
    ap.add_argument("--config", required=True)
    ap.add_argument("--frame", type=int, default=0)
    ap.add_argument("--dot", type=int, default=6, help="점 크기(반지름 px). 3 이하면 속 빈 작은 원으로 표시")
    ap.add_argument("--height", type=int, default=800, help="창 최대 높이(px). 화면에 안 들어가면 줄이기")
    ap.add_argument("--width", type=int, default=1200, help="창 최대 너비(px). 화면에 안 들어가면 줄이기")
    ap.add_argument("--pad", type=float, default=0.15,
                    help="이미지 둘레 여백 비율. 바닥 모서리가 화면 밖에 있으면 여백에 찍는다 (0=없음)")
    ap.add_argument("--size", type=float, nargs=2, default=[1.6, 1.5], metavar=("WIDTH", "DEPTH"),
                    help="바닥 크기(m). WIDTH = 문 벽 길이(③→④), DEPTH = 문 벽→뒷벽(④→⑤). 모르면 대략값")
    ap.add_argument("--points", type=float, nargs=12, help="창 없이 바로 저장: x1 y1 ... x6 y6 (정규화)")
    ap.add_argument("--check", action="store_true", help="기준 화면과 비교해 카메라 이동만 확인")
    a = ap.parse_args()
    size = tuple(a.size)

    if a.check:
        raise SystemExit(check(a, size))

    idx = a.frame
    # 여백까지 포함한 창이 최대 크기를 넘지 않게 이미지를 줄인다
    fit_img = lambda im: fit(im, a.height / (1 + 2 * a.pad), a.width / (1 + 2 * a.pad))
    img = fit_img(read_frame(a, idx))
    if a.points:
        pts = [(round(a.points[i], 4), round(a.points[i + 1], 4)) for i in range(0, 12, 2)]
        save(a, img, pts, size)
        return

    pts, grid = [], True
    win = "floor calibration  (Backspace: undo  g: grid  f/b: frame  Enter: save  ESC: quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)          # 창 모서리를 끌어서 크기 조절 가능

    def on_mouse(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and len(pts) < 6:
            pts.append(Canvas(img, a.pad).to_norm(x, y))
            print(f"{STEPS[len(pts) - 1]}: {pts[-1]}")

    cv2.setMouseCallback(win, on_mouse)
    while True:
        vis, _ = draw(img, pts, size, grid, a.pad, a.dot)
        msg = HINT[len(pts)] if len(pts) < 6 else "check the grid, then ENTER (or s) to save"
        cv2.putText(vis, msg, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(vis, msg, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow(win, vis)
        k = cv2.waitKey(30) & 0xFF
        if k in (ord("u"), 8) and pts:                  # u 또는 Backspace
            pts.pop()
        elif k == ord("g"):
            grid = not grid
        elif k in (ord("f"), ord("b")) and a.video:
            idx = max(0, idx + (30 if k == ord("f") else -30))
            img = fit_img(read_frame(a, idx))
            print(f"프레임 {idx}")
        elif k in (ord("q"), 27):
            print("\n저장하지 않았습니다")
            break
        elif k in (ord("s"), 13, 10):                # s 또는 Enter (한글 입력 상태에서도 Enter 는 먹힘)
            if len(pts) < 6:
                print(f"\n6점을 다 찍으세요 (지금 {len(pts)}/6)")
                continue
            save(a, img, pts, size)
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
