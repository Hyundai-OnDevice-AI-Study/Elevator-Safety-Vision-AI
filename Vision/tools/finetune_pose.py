"""yolo11n-pose 파인튜닝 (윈도우 / CPU 용). 레포 루트에서 실행.

  1단계: python Vision/tools/finetune_pose.py prepare
         - 영상에서 프레임 뽑기 (영상 단위로 train / val / test 분리)
         - yolo11m-pose 로 자동 라벨링, finetune/preview 에 라벨 그린 사진 저장
  (검수) finetune/preview 폴더에서 뼈대가 이상한 사진을 지운다. test 폴더는 꼼꼼히.
  2단계: python Vision/tools/finetune_pose.py train
         - 지운 사진 반영, 외부 데이터(cctv 도난, 캐글 싸움) 조금 섞기
         - 학습, 원래 모델과 test 영상으로 비교, ONNX 변환

  옵션: --step 10 (몇 프레임마다 1장), --epochs 30, --batch 16, --device cpu
  중간에 끊기면: python Vision/tools/finetune_pose.py train --resume
"""
import argparse
import io
import random
import shutil
import urllib.request
import zipfile
from pathlib import Path

import cv2

REPO = Path(__file__).resolve().parents[2]
VISION = REPO / "Vision"
WORK = REPO / "finetune"
EXT = REPO / "finetune_external"

VIDEO_DIRS = ["leash", "lift", "scarf", "normal"]
# 같은 영상의 프레임이 train 과 test 에 섞이면 점수가 가짜로 높게 나와서 영상 단위로 나눈다
VAL_VIDEOS = {"leash_entrap_008", "lift_entrap_003", "normal_hand_003", "normal_ride_003"}
TEST_VIDEOS = {"leash_entrap_009", "leash_entrap_010", "lift_entrap_004",
               "scarf_entrap_002", "normal_crowd_004", "normal_ride_004"}
TEACHER = VISION / "yolo11m-pose.pt"
STUDENT = VISION / "yolo11n-pose.pt"
CCTV_ZIP = "https://github.com/only1jamjam-ctrl/cctv-human-pose-estimation/archive/refs/heads/main.zip"
FIGHT_HF = "Simuletic/CCTV_Aggressive_Poses_Fight_Detection_Dataset"
SPLITS = ["train", "val", "test"]
IMG_EXT = {".jpg", ".jpeg", ".png"}
DATA_YAML = WORK / "data.yaml"
RUN = WORK / "runs" / "ft"


def imwrite(path, img):
    """cv2.imwrite 는 윈도우에서 한글 경로에 저장을 못 하고 조용히 실패한다. 인코딩 후 직접 쓴다."""
    ok, buf = cv2.imencode(Path(path).suffix, img)
    if not ok:
        raise RuntimeError(f"이미지 인코딩 실패: {path}")
    buf.tofile(str(path))


def split_of(stem):
    return "test" if stem in TEST_VIDEOS else "val" if stem in VAL_VIDEOS else "train"


# ---------------------------------------------------------------- prepare
def extract_frames(step):
    counts = dict.fromkeys(SPLITS, 0)
    for d in VIDEO_DIRS:
        for v in sorted((VISION / "videos" / d).glob("*.mp4")):
            sp = split_of(v.stem)
            out = WORK / "ours" / sp / "images"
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
            print(f"  {sp:5s} {v.name:28s} {n:3d}장")
    print("  합계:", counts)


def autolabel(device, conf=0.5, kpt_conf=0.5):
    from ultralytics import YOLO
    teacher = YOLO(str(TEACHER))
    for sp in SPLITS:
        img_dir = WORK / "ours" / sp / "images"
        lbl_dir = WORK / "ours" / sp / "labels"
        prev = WORK / "preview" / sp
        lbl_dir.mkdir(parents=True, exist_ok=True)
        prev.mkdir(parents=True, exist_ok=True)
        n_img = n_person = 0
        for r in teacher.predict(source=str(img_dir), imgsz=640, conf=conf, stream=True,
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
            n_img += 1
            n_person += len(lines)
            if n_img % 100 == 0:
                print(f"  {sp}: {n_img}장 처리 중...")
        print(f"  {sp}: 이미지 {n_img}장, 사람 {n_person}명")


def cmd_prepare(a):
    if WORK.exists():
        ans = input(f"{WORK} 가 이미 있어. 지우고 새로 만들까? (y/n) ")
        if ans.strip().lower() != "y":
            return
        shutil.rmtree(WORK)
    print("[1/2] 프레임 뽑기")
    extract_frames(a.step)
    print("[2/2] 자동 라벨링 (yolo11m-pose, CPU 면 10~20분)")
    autolabel(a.device)
    print(f"\n끝. 이제 {WORK / 'preview'} 폴더에서 뼈대가 이상한 사진을 지우고 train 단계를 실행해.")


# ---------------------------------------------------------------- train
def sync_review():
    removed = 0
    for sp in SPLITS:
        prev = WORK / "preview" / sp
        keep = {p.stem for p in prev.glob("*.jpg")}
        for img in (WORK / "ours" / sp / "images").glob("*.jpg"):
            if img.stem not in keep:
                img.unlink()
                (WORK / "ours" / sp / "labels" / f"{img.stem}.txt").unlink(missing_ok=True)
                removed += 1
    print(f"  검수에서 뺀 프레임: {removed}장")


def get_external():
    cctv = EXT / "cctv"
    if not cctv.exists():
        print("  cctv 도난 데이터 받는 중...")
        with urllib.request.urlopen(CCTV_ZIP) as r:
            zipfile.ZipFile(io.BytesIO(r.read())).extractall(cctv)
    fight = EXT / "fight"
    if not fight.exists():
        print("  캐글 싸움 데이터 받는 중 (Hugging Face)...")
        from huggingface_hub import snapshot_download
        snapshot_download(FIGHT_HF, repo_type="dataset", local_dir=str(fight))
    train_dirs = [p for p in cctv.rglob("data/train") if p.is_dir()]
    return (train_dirs[0] if train_dirs else cctv), fight


def valid_label(txt):
    lines = [l.split() for l in txt.read_text().splitlines() if l.strip()]
    return bool(lines) and all(len(l) == 56 for l in lines)  # class + bbox 4 + 17*3


def find_pairs(root):
    labels = {p.stem: p for p in Path(root).rglob("*.txt")}
    return sorted((img, labels[img.stem]) for img in Path(root).rglob("*")
                  if img.suffix.lower() in IMG_EXT and img.stem in labels and valid_label(labels[img.stem]))


def build_mix(n_cctv, n_fight, seed):
    random.seed(seed)
    mix = WORK / "mix"
    if mix.exists():
        shutil.rmtree(mix)

    def put(img, lbl, sp, prefix):
        for sub in ("images", "labels"):
            (mix / sp / sub).mkdir(parents=True, exist_ok=True)
        name = f"{prefix}_{img.stem}"
        shutil.copy(img, mix / sp / "images" / f"{name}{img.suffix.lower()}")
        shutil.copy(lbl, mix / sp / "labels" / f"{name}.txt")

    for sp in SPLITS:
        for img in sorted((WORK / "ours" / sp / "images").glob("*.jpg")):
            lbl = WORK / "ours" / sp / "labels" / f"{img.stem}.txt"
            if lbl.exists():
                put(img, lbl, sp, "ours")

    ours_n = len(list((mix / "train" / "images").glob("ours_*")))
    if n_cctv <= 0 and n_fight <= 0:                  # 외부 데이터 안 씀: 내려받지도 않는다
        cctv_pairs, fight_pairs = [], []
        print("  외부 데이터 없이 우리 영상만 사용")
    else:
        cctv_dir, fight_dir = get_external()
        cctv_pairs, fight_pairs = find_pairs(cctv_dir), find_pairs(fight_dir)
        print(f"  외부 후보: cctv {len(cctv_pairs)}장, fight {len(fight_pairs)}장")
    cap = ours_n // 4  # 외부 데이터는 우리 train 의 25% 까지만
    if n_cctv + n_fight > cap:
        n_cctv, n_fight = n_cctv * cap // (n_cctv + n_fight), n_fight * cap // (n_cctv + n_fight)
    for img, lbl in random.sample(cctv_pairs, min(n_cctv, len(cctv_pairs))):
        put(img, lbl, "train", "cctv")
    for img, lbl in random.sample(fight_pairs, min(n_fight, len(fight_pairs))):
        put(img, lbl, "train", "fight")

    n = {sp: len(list((mix / sp / "images").glob("*"))) for sp in SPLITS}
    print(f"  최종: {n} | train 중 우리 데이터 {ours_n / max(n['train'], 1):.0%}")
    DATA_YAML.write_text(
        f"path: {mix.as_posix()}\ntrain: train/images\nval: val/images\ntest: test/images\n\n"
        "kpt_shape: [17, 3]\nflip_idx: [0, 2, 1, 4, 3, 6, 5, 8, 7, 10, 9, 12, 11, 14, 13, 16, 15]\n\n"
        "names:\n  0: person\n")


def compare(device, imgsz):
    from ultralytics import YOLO
    rows = []
    for name, w in [("원래 yolo11n-pose", STUDENT), ("파인튜닝", RUN / "weights" / "best.pt")]:
        m = YOLO(str(w)).val(data=str(DATA_YAML), split="test", imgsz=imgsz, device=device,
                             verbose=False, plots=False, project=str(WORK / "runs"), name="val", exist_ok=True)
        rows.append((name, m.box.map50, m.pose.map50, m.pose.map))
    print(f"\n  {'모델':18s} {'box mAP50':>10s} {'pose mAP50':>11s} {'pose mAP50-95':>14s}")
    for r in rows:
        print(f"  {r[0]:18s} {r[1]:10.3f} {r[2]:11.3f} {r[3]:14.3f}")


def cmd_train(a):
    from ultralytics import YOLO
    if a.resume:
        print("[이어서 학습]")
        YOLO(str(RUN / "weights" / "last.pt")).train(resume=True)
    else:
        print("[1/4] 검수 반영")
        sync_review()
        print("[2/4] 외부 데이터 섞기")
        build_mix(a.n_cctv, a.n_fight, a.seed)
        print("[3/4] 학습")
        YOLO(str(STUDENT)).train(
            data=str(DATA_YAML), imgsz=a.imgsz, epochs=a.epochs, batch=a.batch,
            optimizer="AdamW", lr0=0.0005, freeze=10, patience=15,
            device=a.device, workers=a.workers, seed=a.seed,
            project=str(WORK / "runs"), name="ft", exist_ok=True)
    print("[4/4] 비교와 ONNX 변환")
    compare(a.device, a.imgsz)
    best = RUN / "weights" / "best.pt"
    onnx = Path(YOLO(str(best)).export(format="onnx", imgsz=a.imgsz, dynamic=False, simplify=True))
    dst = VISION / "models" / f"yolo11n-pose-ft_{a.imgsz}.onnx"
    shutil.copy(onnx, dst)
    print(f"\n  저장: {dst}")
    print(f"  다음: python Vision/tools/quantize_int8.py {dst.relative_to(VISION).as_posix()} --calib videos/ --mode static  (Vision 폴더에서)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=["prepare", "train"])
    ap.add_argument("--step", type=int, default=10, help="몇 프레임마다 1장 (CPU 면 10 추천)")
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--imgsz", type=int, default=320)
    ap.add_argument("--device", default=None, help="cpu 또는 0 (GPU). 비우면 자동")
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--n-cctv", type=int, default=150)
    ap.add_argument("--n-fight", type=int, default=100)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--resume", action="store_true")
    a = ap.parse_args()
    if a.device is None:
        import torch
        a.device = 0 if torch.cuda.is_available() else "cpu"
    print("device:", a.device)
    cmd_prepare(a) if a.stage == "prepare" else cmd_train(a)


if __name__ == "__main__":
    main()
