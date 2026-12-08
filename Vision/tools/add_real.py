"""[PC] 실제 촬영 영상(videos/real)만 기존 파인튜닝 데이터(finetune/ours)에 추가한다.

기존에 검수한 AI 영상 데이터는 그대로 두고, real 영상 프레임만 뽑아서 yolo11m-pose 로 자동 라벨링한다.
finetune_pose.py prepare 를 다시 돌리면 finetune 폴더 전체가 지워지므로 이 스크립트를 쓴다.

  (레포 루트에서)
  python Vision/tools/add_real.py                 # 추가
  python Vision/tools/add_real.py --remove        # 추가했던 real 프레임만 지우기 (되돌리기)

영상 단위로 train / val / test 를 나눈다. 같은 영상 프레임이 train 과 test 에 섞이면 점수가 가짜로 높게 나온다.
"""
import argparse
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[2]
VISION = ROOT / "Vision"
REAL = VISION / "videos" / "real"
TEACHER = VISION / "yolo11m-pose.pt"

# 사람, 옷, 자세가 겹치지 않게 골랐다. 바꾸려면 여기만 고치면 된다.
VAL_VIDEOS = {"real_006"}
TEST_VIDEOS = {"real_003", "real_009", "real_011"}
SPLITS = ("train", "val", "test")


def split_of(stem):
    return "test" if stem in TEST_VIDEOS else "val" if stem in VAL_VIDEOS else "train"


def imwrite(path, img):
    """cv2.imwrite 는 윈도우 한글 경로에서 조용히 실패한다. 인코딩 후 직접 쓴다."""
    ok, buf = cv2.imencode(Path(path).suffix, img)
    if not ok:
        raise RuntimeError(f"이미지 인코딩 실패: {path}")
    buf.tofile(str(path))


def extract(work, step):
    counts = dict.fromkeys(SPLITS, 0)
    for v in sorted(REAL.glob("*.mp4")):
        sp = split_of(v.stem)
        out = work / "ours" / sp / "images"
        out.mkdir(parents=True, exist_ok=True)
        cap, i, n = cv2.VideoCapture(str(v)), 0, 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            if i % step == 0:
                imwrite(out / f"{v.stem}_f{i:04d}.jpg", frame)
                n += 1
            i += 1
        cap.release()
        counts[sp] += n
        print(f"  {sp:5s} {v.name:16s} {n:3d}장")
    print("  합계:", counts)


def autolabel(work, device, conf=0.5, kpt_conf=0.5):
    from ultralytics import YOLO
    teacher = YOLO(str(TEACHER))
    for sp in SPLITS:
        img_dir = work / "ours" / sp / "images"
        imgs = sorted(img_dir.glob("real_*.jpg"))
        if not imgs:
            continue
        lbl_dir = work / "ours" / sp / "labels"
        prev = work / "preview" / sp
        lbl_dir.mkdir(parents=True, exist_ok=True)
        prev.mkdir(parents=True, exist_ok=True)
        n_person = 0
        for r in teacher.predict(source=[str(p) for p in imgs], imgsz=640, conf=conf, stream=True,
                                 verbose=False, device=device):
            lines = []
            if r.boxes is not None and len(r.boxes):
                boxes = r.boxes.xywhn.cpu().numpy()
                kxy = r.keypoints.xyn.cpu().numpy()
                kc = r.keypoints.conf.cpu().numpy()
                for b, k, c in zip(boxes, kxy, kc):
                    parts = ["0"] + [f"{x:.6f}" for x in b]
                    for (x, y), s in zip(k, c):
                        parts += [f"{x:.6f}", f"{y:.6f}", "2"] if s >= kpt_conf else ["0", "0", "0"]
                    lines.append(" ".join(parts))
            stem = Path(r.path).stem
            (lbl_dir / f"{stem}.txt").write_text("\n".join(lines))
            imwrite(prev / f"{stem}.jpg", r.plot())
            n_person += len(lines)
        print(f"  {sp}: 이미지 {len(imgs)}장, 사람 {n_person}명")


def remove(work):
    n = 0
    for p in list((work / "ours").glob("*/*/real_*")) + list((work / "preview").glob("*/real_*")):
        p.unlink()
        n += 1
    print(f"  real 파일 {n}개 삭제")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--work", default=str(ROOT / "finetune"), help="파인튜닝 작업 폴더 (기본: 레포/finetune)")
    ap.add_argument("--step", type=int, default=10, help="몇 프레임마다 1장 (real 영상은 30fps)")
    ap.add_argument("--device", default=None, help="cpu 또는 0 (GPU)")
    ap.add_argument("--remove", action="store_true", help="추가했던 real 프레임만 지우기")
    a = ap.parse_args()
    work = Path(a.work)
    if not (work / "ours").exists():
        raise SystemExit(f"{work / 'ours'} 가 없습니다. --work 로 오늘 아침 파인튜닝 폴더를 지정하세요.")
    if a.remove:
        remove(work)
        return
    remove(work)  # 다시 돌려도 중복되지 않게 이전 real 파일부터 정리
    print("[1/2] real 영상 프레임 뽑기")
    extract(work, a.step)
    print("[2/2] 자동 라벨링 (yolo11m-pose)")
    autolabel(work, a.device)
    print(f"\n끝. {work / 'preview'} 에서 real_ 로 시작하는 사진을 검수하고 train 단계를 실행하세요.")


if __name__ == "__main__":
    main()
