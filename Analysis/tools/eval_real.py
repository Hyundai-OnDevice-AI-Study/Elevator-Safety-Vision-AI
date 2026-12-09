"""[Pi] 실제 촬영 영상(Vision/videos/real)을 지정한 모델로 기록하고 채점까지 한 번에 한다.

real_labels.json 에 영상마다 카메라 설정(cfg), 사고/정상(expected_max_level 3/0), 사고 시작 시각,
문 이벤트를 적어 두면 된다. 설정의 모델과 입력 크기만 바꾼 복사본을 만들어 쓰므로 원본 설정은 그대로다.

  (Analysis 폴더에서)
  python tools/eval_real.py --model yolo11n-pose-ft256real_int8_static --size 256 --rules config/rules_final.json
  python tools/eval_real.py ... --skip-record      # 이미 기록했으면 채점만 다시
"""
import argparse
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ANALYSIS = os.path.dirname(HERE)
VISION = os.path.join(os.path.dirname(ANALYSIS), "Vision")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--labels", default=os.path.join(ANALYSIS, "config", "scenarios", "real_labels.json"))
    ap.add_argument("--model", required=True, help="models 폴더의 파일 이름 (.onnx 빼고)")
    ap.add_argument("--size", type=int, required=True, help="모델 입력 크기 (256, 320 등)")
    ap.add_argument("--rules", default=os.path.join(ANALYSIS, "config", "rules.json"))
    ap.add_argument("--tag", help="결과 폴더 이름 (기본: real_<모델이름>)")
    ap.add_argument("--skip-record", action="store_true", help="기록은 건너뛰고 채점만")
    a = ap.parse_args()

    tag = a.tag or f"real_{a.model}"
    cfg_dir = os.path.join(VISION, "config", tag)
    pose_dir = os.path.join(ANALYSIS, "data", "poses", tag)
    os.makedirs(cfg_dir, exist_ok=True)
    os.makedirs(pose_dir, exist_ok=True)

    items = json.load(open(a.labels, encoding="utf-8"))
    out = []
    for it in items:
        name = it["name"]
        video = os.path.join(VISION, "videos", "real", f"{name}.mp4")
        src_cfg = os.path.join(VISION, "config", it["cfg"])
        if not os.path.exists(video) or not os.path.exists(src_cfg):
            print(f"  건너뜀: {name} (영상 또는 설정 {it['cfg']} 없음)")
            continue
        cfg = json.load(open(src_cfg, encoding="utf-8"))
        cfg["vision"]["pose_model"] = f"models/{a.model}.onnx"
        cfg["vision"]["input_size"] = a.size
        cfg_path = os.path.join(cfg_dir, f"{name}.json")
        json.dump(cfg, open(cfg_path, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
        pose_path = os.path.join(pose_dir, f"{name}.jsonl")

        if not a.skip_record:
            r = subprocess.run(
                [sys.executable, "-m", "door_vision.vision_process", "--config", cfg_path,
                 "--source", video, "--record", pose_path],
                cwd=VISION, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
            if r.returncode != 0 or not os.path.exists(pose_path):
                print(f"  실패: {name}\n{r.stderr[-800:]}")
                continue
            print(f"  기록 완료: {name}")

        e = {k: v for k, v in it.items() if k != "cfg" and v is not None}
        e["poses"] = pose_path
        e["vision_config"] = cfg_path
        out.append(e)

    lab_path = os.path.join(ANALYSIS, "config", "scenarios", f"labels_{tag}.json")
    json.dump(out, open(lab_path, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"\n라벨 {len(out)}개 -> {lab_path}\n")
    subprocess.run([sys.executable, os.path.join(HERE, "evaluate.py"), "--labels", lab_path, "--rules", a.rules],
                   cwd=ANALYSIS)


if __name__ == "__main__":
    main()
