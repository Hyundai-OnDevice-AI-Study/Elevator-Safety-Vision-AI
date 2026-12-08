"""[Pi에서 실행] 영상별 end-to-end 시간 측정: 프레임 한 장이 디코딩부터 상태 판정까지 걸리는 시간.

vision_process.run_vision() 과 같은 순서로 같은 코드를 부르고, 단계마다 시간을 잰다.
실시간 재생이 아니라 모든 프레임을 바로바로 처리한다 (프레임을 버리지 않으므로 순수 처리 시간이 나온다).

  단계        재는 것                                              코드
  decode      영상에서 프레임 1장 읽기                              cv2.VideoCapture.read()
  resize      설정의 resize_width 로 줄이기                         cv2.resize (video_source.read 와 같음)
  pre         letterbox + to_blob                                  PoseEstimator.last_timing
  infer       모델 실행 (session.run)                               PoseEstimator.last_timing
  post        NMS, 좌표 되돌리기                                    PoseEstimator.last_timing
  track       사람 번호 붙이기                                       IouTracker.update()
  msg         PoseFrame 만들기 + json 직렬화 (UDP/기록과 같은 일)      PoseFrame(...).to_json()
  analysis    자세 해석 + 상태 머신                                  AnalysisPipeline.handle()
  total       위 전부. e2e FPS = 1000 / total 평균

  python tools/e2e_bench.py --models models/yolo11n-pose_320_int8_static.onnx \
         --videos videos/leash videos/scarf videos/lift --out e2e_320int8.csv

  # 모델 여러 개 비교
  python tools/e2e_bench.py --models models/yolo11n-pose_320.onnx models/yolo11n-pose_320_int8_static.onnx \
         models/yolo11n-pose_256_int8_static.onnx --videos videos/leash
"""
import argparse
import csv
import glob
import json
import os
import sys
import time

import cv2
import numpy as np

_VISION = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_ROOT = os.path.dirname(_VISION)
for _d in (_VISION, os.path.join(_ROOT, "common"), os.path.join(_ROOT, "Analysis")):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from door_common.door_geometry import DoorGeometry  # noqa: E402
from door_common.messages import Person, PoseFrame, round_kpts, to_json  # noqa: E402
from door_analysis.pipeline import AnalysisPipeline  # noqa: E402
from door_vision.pose_estimator import PoseEstimator  # noqa: E402
from door_vision.tracker import IouTracker  # noqa: E402
from door_vision.kpt_filter import KeypointFilter  # noqa: E402

STAGES = ["decode", "resize", "pre", "infer", "post", "track", "msg", "analysis", "total"]
LIFT_A = {"lift_entrap_001", "lift_entrap_003", "lift_entrap_004"}


def config_for(video, cfg_dir):
    """영상 이름에 맞는 설정 파일 (vision_<이름>.json). lift 001/003/004 는 vision_lift_a.json."""
    name = os.path.splitext(os.path.basename(video))[0]
    cands = [f"vision_{name}.json"]
    if name in LIFT_A or name.startswith("lift_"):
        cands.append("vision_lift_a.json")
    if name.startswith("cam03"):
        cands.append("vision_cam03.json")
    for c in cands:
        p = os.path.join(cfg_dir, c)
        if os.path.exists(p):
            return p
    return None


def list_videos(paths):
    out = []
    for p in paths:
        out += sorted(glob.glob(os.path.join(p, "**", "*.mp4"), recursive=True)) if os.path.isdir(p) else [p]
    return out


def run_one(model_path, video, cfg, rules, threads, warmup, max_frames):
    vc = cfg["vision"]
    door = DoorGeometry.from_config(cfg)
    pose = PoseEstimator(model_path, None, vc.get("conf_thr", 0.4), vc.get("iou_thr", 0.5),
                         vc.get("max_persons", 5), threads)
    tracker = IouTracker()
    kfilter = KeypointFilter(vc.get("kpt_filter"))
    pipe = AnalysisPipeline(door, rules, door_state="closed", car_state="stopped", start_ts=0.0)
    rw = vc.get("resize_width")
    cap = cv2.VideoCapture(video)
    vfps = cap.get(cv2.CAP_PROP_FPS) or 24.0

    ok, first = cap.read()                                  # 준비 운동 (모델 첫 호출이 느림)
    if not ok:
        return None, vfps
    for _ in range(warmup):
        pose(first)
    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)

    rows, idx = [], 0
    while True:
        t0 = time.perf_counter()
        ok, frame = cap.read()
        t1 = time.perf_counter()
        if not ok:
            break
        if rw and frame.shape[1] != rw:
            frame = cv2.resize(frame, (rw, int(frame.shape[0] * rw / frame.shape[1])))
        t2 = time.perf_counter()
        raw = pose(frame)
        t3 = time.perf_counter()
        ids = tracker.update([r.bbox for r in raw])
        kps = kfilter(ids, [r.bbox for r in raw], [r.kpts for r in raw], idx, int(frame.shape[1]), int(frame.shape[0]))
        t4 = time.perf_counter()
        persons = [Person(int(t), round(r.score, 3), [round(float(v), 4) for v in r.bbox],
                          round_kpts(k.tolist())) for t, r, k in zip(ids, raw, kps)]
        pf = PoseFrame(ts=idx / vfps, frame_id=idx, persons=persons, pets=[],
                       infer_ms=round(pose.last_timing["infer_ms"], 1), source=video,
                       img_w=int(frame.shape[1]), img_h=int(frame.shape[0]))
        to_json(pf)
        t5 = time.perf_counter()
        pipe.handle(pf)
        t6 = time.perf_counter()
        lt = pose.last_timing
        rows.append({"decode": (t1 - t0) * 1e3, "resize": (t2 - t1) * 1e3,
                     "pre": lt["pre_ms"], "infer": lt["infer_ms"], "post": lt["post_ms"],
                     "track": (t4 - t3) * 1e3, "msg": (t5 - t4) * 1e3, "analysis": (t6 - t5) * 1e3,
                     "total": (t6 - t0) * 1e3})
        idx += 1
        if max_frames and idx >= max_frames:
            break
    cap.release()
    return rows, vfps


def summarize(rows):
    s = {k: float(np.mean([r[k] for r in rows])) for k in STAGES}
    s["p95"] = float(np.percentile([r["total"] for r in rows], 95))
    s["fps"] = 1000.0 / s["total"]
    s["frames"] = len(rows)
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--models", nargs="+", required=True)
    ap.add_argument("--videos", nargs="+", default=["videos"])
    ap.add_argument("--config-dir", default=os.path.join(_VISION, "config"))
    ap.add_argument("--rules", default=os.path.join(_ROOT, "Analysis", "config", "rules.json"))
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--warmup", type=int, default=10)
    ap.add_argument("--max-frames", type=int, default=0, help="영상마다 최대 프레임 (0 = 전부)")
    ap.add_argument("--out", help="영상별 결과 csv 저장 경로")
    a = ap.parse_args()

    rules = json.load(open(a.rules, encoding="utf-8")) if os.path.exists(a.rules) else {}
    videos = list_videos(a.videos)
    if not videos:
        sys.exit("영상이 없습니다: --videos 경로 확인")

    table = []
    for m in a.models:
        mname = os.path.basename(m)
        all_rows = []
        print(f"\n=== {mname}  (스레드 {a.threads})")
        print(f"{'video':24s} {'frames':>6s} {'decode':>7s} {'pre':>6s} {'infer':>7s} {'post':>5s} "
              f"{'track':>6s} {'msg':>5s} {'anal':>5s} {'total':>7s} {'p95':>7s} {'fps':>5s} {'실시간':>6s}")
        for v in videos:
            cpath = config_for(v, a.config_dir)
            vname = os.path.splitext(os.path.basename(v))[0]
            if not cpath:
                print(f"{vname:24s}  건너뜀 (설정 파일 없음)")
                continue
            cfg = json.load(open(cpath, encoding="utf-8"))
            rows, vfps = run_one(m, v, cfg, rules, a.threads, a.warmup, a.max_frames)
            if not rows:
                print(f"{vname:24s}  건너뜀 (영상 읽기 실패)")
                continue
            s = summarize(rows)
            ok = "가능" if s["fps"] >= vfps else f"{s['fps'] / vfps * 100:.0f}%"
            print(f"{vname:24s} {s['frames']:6d} {s['decode'] + s['resize']:7.1f} {s['pre']:6.1f} "
                  f"{s['infer']:7.1f} {s['post']:5.1f} {s['track']:6.2f} {s['msg']:5.2f} {s['analysis']:5.2f} "
                  f"{s['total']:7.1f} {s['p95']:7.1f} {s['fps']:5.1f} {ok:>6s}")
            all_rows += rows
            table.append({"model": mname, "video": vname, "video_fps": round(vfps, 1),
                          **{k: round(s[k], 2) for k in STAGES + ["p95", "fps"]}, "frames": s["frames"]})
        if all_rows:
            s = summarize(all_rows)
            print(f"{'전체':24s} {s['frames']:6d} {s['decode'] + s['resize']:7.1f} {s['pre']:6.1f} "
                  f"{s['infer']:7.1f} {s['post']:5.1f} {s['track']:6.2f} {s['msg']:5.2f} {s['analysis']:5.2f} "
                  f"{s['total']:7.1f} {s['p95']:7.1f} {s['fps']:5.1f}")
            share = s["infer"] / s["total"] * 100
            print(f"→ 추론이 전체의 {share:.0f}%. 목표 8fps(125ms) "
                  f"{'충족' if s['total'] <= 125 else '미달'}, 영상 속도({vfps:.0f}fps) 실시간 "
                  f"{'가능' if s['fps'] >= vfps else '불가 (프레임을 건너뛰며 처리)'}")
            table.append({"model": mname, "video": "_전체", "video_fps": "",
                          **{k: round(s[k], 2) for k in STAGES + ["p95", "fps"]}, "frames": s["frames"]})

    print("\n시간 단위 ms. decode 는 decode + resize. 영상 읽기를 빼고 카메라를 쓰면 decode 대신 카메라 캡처 시간이 든다.")
    if a.out and table:
        with open(a.out, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.DictWriter(f, fieldnames=list(table[0].keys()))
            w.writeheader()
            w.writerows(table)
        print(f"저장: {a.out}")


if __name__ == "__main__":
    main()
