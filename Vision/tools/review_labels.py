"""라벨 검수 도구: 사진마다 사람 번호를 보여주고, 거울 속 사람 같은 잘못된 라벨을 지운다. 레포 루트에서 실행.

  python Vision/tools/review_labels.py test            # test 전체
  python Vision/tools/review_labels.py train --multi   # 사람이 2명 이상인 사진만 (거울 장면 찾기용)
  python Vision/tools/review_labels.py train --only lift   # 파일 이름에 lift 가 들어간 사진만
  python Vision/tools/review_labels.py train --suggest review_suggest.json   # 추천 목록의 사진만, 추천한 사람은 미리 빨간색
  python Vision/tools/review_labels.py train --suggest review_suggest.json --all   # 사진 전부 보면서 추천도 미리 표시

창에서 쓰는 키
  1~9      그 번호 사람을 지움 표시 (한 번 더 누르면 취소). 빨간색 = 지워질 사람
  Enter    저장하고 다음 사진
  스페이스  변경 없이 다음 사진
  d        사진 전체를 학습에서 빼기
  b        이전 사진으로
  q        종료 (어디까지 했는지 기억해서 다음에 이어서 시작)

저장하면 finetune/ours 의 라벨과 finetune/preview 사진이 같이 바뀐다.
--suggest 를 쓰면 화면 위에 추천 이유가 나온다. 맞으면 Enter, 사람 표시가 틀리면 번호로 고친 뒤 Enter,
"drop" 추천인데 동의하면 d, 아니면 스페이스.
다 고친 뒤 python Vision/tools/finetune_pose.py train 을 다시 돌리면 반영된다.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parents[2]
WORK = REPO / "finetune"
SKELETON = [(15, 13), (13, 11), (16, 14), (14, 12), (11, 12), (5, 11), (6, 12), (5, 6), (5, 7),
            (6, 8), (7, 9), (8, 10), (1, 2), (0, 1), (0, 2), (1, 3), (2, 4), (3, 5), (4, 6)]
COLORS = [(255, 128, 0), (0, 200, 0), (255, 0, 255), (0, 200, 255), (255, 255, 0),
          (128, 0, 255), (0, 128, 255), (200, 200, 200), (128, 255, 128)]
RED = (0, 0, 255)
MAX_W, MAX_H = 1400, 850


def imread(p):
    return cv2.imdecode(np.fromfile(str(p), dtype=np.uint8), cv2.IMREAD_COLOR)


def imwrite(p, img):  # cv2.imwrite 는 윈도우 한글 경로에서 조용히 실패해서 직접 쓴다
    ok, buf = cv2.imencode(Path(p).suffix, img)
    if ok:
        buf.tofile(str(p))


def read_label(p):
    if not p.exists():
        return []
    return [l for l in p.read_text().splitlines() if l.strip()]


def match_people(lines, people):
    """추천 목록의 사람(박스 가운데 좌표)을 지금 라벨 줄 번호로 찾는다. 다른 PC 에서 라벨 순서가 달라도 맞도록."""
    out = set()
    for p in people:
        best, bd = None, 0.06
        for i, line in enumerate(lines):
            cx, cy = (float(v) for v in line.split()[1:3])
            d = ((cx - p["cx"]) ** 2 + (cy - p["cy"]) ** 2) ** 0.5
            if d < bd:
                best, bd = i, d
        if best is not None:
            out.add(best)
    return out


def draw(img, lines, marked, header):
    h, w = img.shape[:2]
    out = img.copy()
    for i, line in enumerate(lines):
        v = np.array(line.split()[1:], dtype=np.float32)
        cx, cy, bw, bh = v[:4] * [w, h, w, h]
        x1, y1, x2, y2 = int(cx - bw / 2), int(cy - bh / 2), int(cx + bw / 2), int(cy + bh / 2)
        kp = v[4:].reshape(17, 3)
        col = RED if i in marked else COLORS[i % len(COLORS)]
        thick = max(2, w // 400)
        for a, b in SKELETON:
            if kp[a, 2] > 0 and kp[b, 2] > 0:
                cv2.line(out, (int(kp[a, 0] * w), int(kp[a, 1] * h)),
                         (int(kp[b, 0] * w), int(kp[b, 1] * h)), col, thick)
        for x, y, s in kp:
            if s > 0:
                cv2.circle(out, (int(x * w), int(y * h)), thick + 2, col, -1)
        cv2.rectangle(out, (x1, y1), (x2, y2), col, thick)
        tag = f"{i + 1}" + (" X" if i in marked else "")
        fs = max(1.0, w / 900)
        (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, fs, 3)
        cv2.rectangle(out, (x1, max(0, y1 - th - 12)), (x1 + tw + 12, max(th + 12, y1)), col, -1)
        cv2.putText(out, tag, (x1 + 6, max(th + 6, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, fs, (255, 255, 255), 3)
    s = min(MAX_W / w, MAX_H / h, 1.0)
    out = cv2.resize(out, (int(w * s), int(h * s)))
    rows = [r for r in header.split("\n") if r] or [""]
    if out.shape[1] < 900:                                   # 세로 영상은 화면이 좁아서 왼쪽에 여백을 붙인다
        out = cv2.copyMakeBorder(out, 0, 0, 0, 900 - out.shape[1], cv2.BORDER_CONSTANT, value=(40, 40, 40))
    cv2.rectangle(out, (0, 0), (out.shape[1], 30 * len(rows) + 6), (0, 0, 0), -1)
    for i, r in enumerate(rows):
        cv2.putText(out, r, (8, 24 + 30 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.65,
                    (0, 220, 255) if i else (255, 255, 255), 2)
    return out


def save(img_path, lbl_path, prev_path, lines, marked):
    keep = [l for i, l in enumerate(lines) if i not in marked]
    lbl_path.write_text("\n".join(keep))
    imwrite(prev_path, draw(imread(img_path), keep, set(), ""))  # 미리보기도 고친 라벨로 다시 그림
    return len(lines) - len(keep)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("split", choices=["train", "val", "test"])
    ap.add_argument("--multi", action="store_true", help="사람이 2명 이상인 사진만")
    ap.add_argument("--restart", action="store_true", help="처음부터 다시 보기")
    ap.add_argument("--only", help="파일 이름에 이 글자가 들어간 사진만 (예: lift, scarf)")
    ap.add_argument("--suggest", help="추천 목록 json (review_suggest.json). 그 사진만 보고 추천한 사람은 미리 표시")
    ap.add_argument("--all", action="store_true", help="--suggest 와 같이: 추천 없는 사진까지 전부 보기")
    a = ap.parse_args()

    img_dir = WORK / "ours" / a.split / "images"
    lbl_dir = WORK / "ours" / a.split / "labels"
    prev_dir = WORK / "preview" / a.split
    state_file = WORK / f"review_{a.split}{'_multi' if a.multi else ''}{'_' + a.only if a.only else ''}{'_suggest' if a.suggest else ''}{'_all' if a.all else ''}.json"
    sug = {}
    if a.suggest:
        sug = {k.split("/", 1)[1]: v for k, v in json.loads(Path(a.suggest).read_text(encoding="utf-8")).items()
               if k.split("/", 1)[0] == a.split}

    imgs = sorted(img_dir.glob("*.jpg"))
    if a.suggest and not a.all:
        imgs = [p for p in imgs if p.stem in sug]
    if a.only:
        imgs = [p for p in imgs if a.only in p.stem]
    if a.multi:
        imgs = [p for p in imgs if len(read_label(lbl_dir / f"{p.stem}.txt")) >= 2]
    if not imgs:
        print("볼 사진이 없어.")
        return
    pos = 0
    if state_file.exists() and not a.restart:
        last = json.loads(state_file.read_text()).get("last")
        names = [p.name for p in imgs]
        if last in names:
            pos = min(names.index(last) + 1, len(imgs) - 1)
            print(f"이어서 시작: {pos + 1}번째 사진부터 (처음부터 보려면 --restart)")

    win = "review  (1-9 mark | Enter save | Space skip | d drop | b back | q quit)"
    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    removed_people = removed_imgs = 0
    while 0 <= pos < len(imgs):
        img_path = imgs[pos]
        if not img_path.exists():  # 이전에 d 로 뺀 사진
            pos += 1
            continue
        lbl_path = lbl_dir / f"{img_path.stem}.txt"
        prev_path = prev_dir / f"{img_path.stem}.jpg"
        lines, marked = read_label(lbl_path), set()
        s = sug.get(img_path.stem)
        if s:
            marked = match_people(lines, s.get("people", []))
        img = imread(img_path)
        while True:
            head = f"[{pos + 1}/{len(imgs)}] {img_path.stem}  people:{len(lines)}  marked:{sorted(m + 1 for m in marked)}"
            if s:
                head += f"\nsuggest: {s.get('note', '')}"
            cv2.imshow(win, draw(img, lines, marked, head))
            k = cv2.waitKey(0) & 0xFF
            if ord("1") <= k <= ord("9") and k - ord("1") < len(lines):
                marked ^= {k - ord("1")}
            elif k in (13, 10):  # Enter
                if marked:
                    removed_people += save(img_path, lbl_path, prev_path, lines, marked)
                pos += 1
                break
            elif k == 32:  # Space
                pos += 1
                break
            elif k == ord("d"):
                img_path.unlink()
                lbl_path.unlink(missing_ok=True)
                prev_path.unlink(missing_ok=True)
                removed_imgs += 1
                pos += 1
                break
            elif k == ord("b"):
                pos = max(0, pos - 1)
                break
            elif k == ord("q") or k == 27:
                pos = -1
                break
        if pos > 0:
            state_file.write_text(json.dumps({"last": imgs[min(pos, len(imgs)) - 1].name}))
    cv2.destroyAllWindows()
    print(f"끝. 지운 사람 {removed_people}명, 뺀 사진 {removed_imgs}장")
    print("다 고쳤으면: python Vision/tools/finetune_pose.py train")


if __name__ == "__main__":
    main()
