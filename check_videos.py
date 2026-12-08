"""영상 여러 개를 한 번에 돌려 '사람을 잘 잡는지'와 '판정이 어떻게 나오는지'를 표로 본다 (로컬 확인용).

  python check_videos.py                                   # Vision/videos 아래 모든 영상
  python check_videos.py Vision/videos/leash Vision/videos/scarf
  python check_videos.py Vision/videos/normal --save out/check     # 결과 영상(mp4)도 저장
  python check_videos.py --model Vision/models/yolo11n-pose_320_int8_static.onnx   # 모델만 바꿔 비교
  python check_videos.py --no-kpt-filter                    # 튀는 관절 거르기 끄고 비교

영상마다 설정 파일을 자동으로 고른다 (choose_config). 모든 프레임을 처리하고(실시간 건너뛰기 없음),
시간은 영상 시간(프레임 번호 / fps)을 쓴다.

문 상태: run_video.py 와 같이 Analysis/config/scenarios/video_events.json 에서 영상 이름(없으면 _default)으로
문 이벤트를 읽는다. 실제 시스템(pipeline.py)처럼 문이 'open' 인 동안은 자세 판정을 하지 않고 기록도 지운다
(closing·closed 에서만 판정). --events none 이면 문을 무시하고 모든 프레임을 판정한다(예전 방식).

표의 칸
  검출%     : 사람이 1명 이상 잡힌 프레임 비율
  평균인원  : 프레임당 잡힌 사람 수 (실제 인원보다 많으면 가짜 사람, 적으면 놓침)
  관절신뢰  : 잡힌 사람의 몸통·팔다리 관절(얼굴 제외) 평균 신뢰도
  판정초    : 문이 열려 있지 않아 자세 판정을 한 시간(초)
  최고(전체): 문 상태를 무시하고 모든 프레임을 판정했을 때 최고 수준 (0 정상 / 1 관찰 / 2 주의 / 3 위험)
  최고(닫힘): 문이 closing·closed 인 동안만 판정했을 때 최고 수준  ← 실제 시스템과 같은 값
  첫 위험   : 문이 closing·closed 인 동안 처음 3(위험)이 나온 영상 시각
  근거      : 위험·주의가 나온 동안의 판단 근거
결과는 out/check_videos.csv 에도 저장된다.
"""
import argparse
import contextlib
import csv
import glob
import io
import json
import os
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
for _d in ("common", "Vision", "Analysis"):
    if os.path.join(ROOT, _d) not in sys.path:
        sys.path.insert(0, os.path.join(ROOT, _d))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from door_analysis.pose_features import PoseAnalyzer  # noqa: E402
from door_common.door_geometry import DoorGeometry  # noqa: E402
from door_common.messages import Person, PoseFrame, round_kpts  # noqa: E402
from door_vision.pose_estimator import PoseEstimator  # noqa: E402
from door_vision.tracker import IouTracker  # noqa: E402
from door_vision.kpt_filter import KeypointFilter  # noqa: E402

CFG = os.path.join(ROOT, "Vision", "config")
EVENTS = os.path.join(ROOT, "Analysis", "config", "scenarios", "video_events.json")


def choose_config(stem: str) -> str:
    """영상 이름으로 설정 파일 고르기. 새 카메라 영상이 생기면 여기에 한 줄 추가."""
    own = os.path.join(CFG, f"vision_{stem}.json")
    if os.path.exists(own):                                # 영상 전용 설정이 있으면 먼저 (새로 찍은 영상 등)
        return own
    if stem.startswith("normal_"):                         # 나머지 정상 영상은 모두 같은 설정 (CAM_03)
        return os.path.join(CFG, "vision_normal.json")
    if stem.startswith("cam03"):
        return os.path.join(CFG, "vision_cam03_leash_drag.json")
    if stem == "leash_entrap_006":
        return os.path.join(CFG, "vision_leash_entrap_006_up.json")
    if stem.startswith("lift_"):
        return os.path.join(CFG, "vision_lift_a.json")
    return os.path.join(CFG, "vision.json")


def vision_path(p: str) -> str:
    return p if os.path.isabs(p) else os.path.join(ROOT, "Vision", p)


def door_events(arg, stem):
    """영상의 문 이벤트 [(초, 상태), ...]. None 이면 문 무시."""
    if arg and arg.lower() == "none":
        return None
    table = json.load(open(arg or EVENTS, encoding="utf-8"))
    key = stem if stem in table else "_default"
    evs = sorted((float(e[0]), e[2]) for e in table[key] if e[1] == "door")
    return evs, key


def door_at(evs, t, start="closed"):
    state = start
    for et, v in evs:
        if et <= t + 1e-6:
            state = v
        else:
            break
    return state


def run_one(video, cfg_path, rules, model_override, save_dir, quiet, evs=None, kpt_filter=True):
    from door_vision.draw import draw_overlay
    cfg = json.load(open(cfg_path, encoding="utf-8"))
    vc = cfg["vision"]
    door = DoorGeometry.from_config(cfg)
    model = model_override or vision_path(vc["pose_model"])
    pose = PoseEstimator(model, None, vc.get("conf_thr", 0.4), vc.get("iou_thr", 0.5),
                         vc.get("max_persons", 5), vc.get("threads", 4))
    tracker = IouTracker()
    kfilter = KeypointFilter({**(vc.get("kpt_filter") or {}), **({} if kpt_filter else {"enabled": False})})
    analyzer = PoseAnalyzer(door, rules.get("pose"))        # 문이 열린 동안은 쉬는 분석기 (실제 시스템과 같음)
    an_all = PoseAnalyzer(door, rules.get("pose"))          # 문 상태 무시하고 모든 프레임 판정 (비교용)
    cap = cv2.VideoCapture(video)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    rw = vc.get("resize_width")
    writer = None
    n = det = 0
    persons_n, kconf, max_lv, first3, reasons, infer = [], [], 0, None, set(), []
    max_all, judged, was_open = 0, 0, False
    idx = -1
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        idx += 1
        if rw and frame.shape[1] != rw:
            frame = cv2.resize(frame, (rw, int(frame.shape[0] * rw / frame.shape[1])))
        t = idx / fps
        raw = pose(frame)
        infer.append(pose.last_timing["infer_ms"])
        ids = tracker.update([r.bbox for r in raw])
        kps = kfilter(ids, [r.bbox for r in raw], [r.kpts for r in raw], idx, int(frame.shape[1]), int(frame.shape[0]))
        persons = [Person(int(i), round(r.score, 3), [round(float(v), 4) for v in r.bbox],
                          round_kpts(k.tolist())) for i, r, k in zip(ids, raw, kps)]
        pf = PoseFrame(ts=t, frame_id=idx, persons=persons, infer_ms=infer[-1], source=video,
                       img_w=int(frame.shape[1]), img_h=int(frame.shape[0]))
        dstate = door_at(evs, t) if evs is not None else "closed"
        out = io.StringIO()
        with contextlib.redirect_stdout(out) if quiet else contextlib.nullcontext():
            a_all = an_all.update(pf)
            if dstate == "open":                            # pipeline.py 와 같이: 판정 끄고 기록 지우기
                if not was_open:
                    analyzer.reset()
                a = None
            else:
                a = analyzer.update(pf)
        was_open = dstate == "open"
        max_all = max([max_all] + [p.level for p in a_all.persons])
        n += 1
        judged += a is not None
        det += bool(persons)
        persons_n.append(len(persons))
        for r in raw:
            kconf.append(float(np.mean(r.kpts[5:, 2])))
        for p in (a.persons if a is not None else []):
            if p.level > max_lv:
                max_lv = p.level
            if p.level >= 2:
                reasons.update(x for x in p.reasons if not x.startswith(("hold", "not_visible", "no_valid")))
            if p.level >= 3 and first3 is None:
                first3 = t
        if save_dir:
            vis = draw_overlay(frame, pf, door, assessment=a)
            cv2.putText(vis, f"door {dstate}" + (" (no judge)" if a is None else ""), (10, vis.shape[0] - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255) if a is None else (0, 255, 0), 2, cv2.LINE_AA)
            if writer is None:
                os.makedirs(save_dir, exist_ok=True)
                path = os.path.join(save_dir, os.path.splitext(os.path.basename(video))[0] + "_check.mp4")
                writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), fps, (vis.shape[1], vis.shape[0]))
            writer.write(vis)
    cap.release()
    if writer is not None:
        writer.release()
    return {"video": os.path.splitext(os.path.basename(video))[0], "config": os.path.basename(cfg_path),
            "frames": n, "det_pct": round(100 * det / max(n, 1), 1),
            "persons": round(float(np.mean(persons_n)), 2) if persons_n else 0,
            "kconf": round(float(np.mean(kconf)), 2) if kconf else 0,
            "judged_s": round(judged / fps, 1), "max_level_all": max_all,
            "max_level": max_lv, "first_danger_s": None if first3 is None else round(first3, 2),
            "reasons": ",".join(sorted(reasons)), "infer_ms": round(float(np.mean(infer[5:] or infer)), 1)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="*", default=[os.path.join(ROOT, "Vision", "videos")],
                    help="영상 파일 또는 폴더 (폴더면 아래 모든 mp4/mov)")
    ap.add_argument("--rules", default=os.path.join(ROOT, "Analysis", "config", "rules.json"))
    ap.add_argument("--model", help="설정 파일의 pose_model 대신 쓸 모델 (예: INT8)")
    ap.add_argument("--save", help="결과 영상(mp4)을 저장할 폴더")
    ap.add_argument("--csv", default=os.path.join(ROOT, "out", "check_videos.csv"))
    ap.add_argument("--events", help="문 이벤트 파일 (기본: video_events.json). none 이면 문 무시, 모든 프레임 판정")
    ap.add_argument("--verbose", action="store_true", help="해석 코드의 디버그 출력([glitch] 등)도 보기")
    ap.add_argument("--no-kpt-filter", action="store_true", help="튀는 관절 거르기 끄기 (비교용)")
    a = ap.parse_args()

    videos = []
    for p in a.paths:
        if os.path.isdir(p):
            videos += sorted(f for f in glob.glob(os.path.join(p, "**", "*"), recursive=True)
                             if f.lower().endswith((".mp4", ".mov")))
        elif os.path.isfile(p):
            videos.append(p)
        else:
            print(f"없는 경로: {p}")
    if not videos:
        raise SystemExit(f"영상이 없습니다: {' '.join(a.paths)}\n"
                         "폴더 경로가 맞는지, 그 폴더에 mp4/mov 파일이 있는지 확인하세요 (dir 로 보기).")
    rules = json.load(open(a.rules, encoding="utf-8"))
    rows = []
    print(f"영상 {len(videos)}개, 모델 {'설정 파일 값' if not a.model else a.model}\n")
    hdr = (f"{'영상':24s} {'설정':34s} {'문이벤트':22s} {'검출%':>6s} {'평균인원':>7s} {'관절신뢰':>7s} {'판정초':>6s} "
           f"{'최고(전체)':>9s} {'최고(닫힘)':>9s} {'첫 위험':>7s}  근거")
    print(hdr)
    print("-" * len(hdr))
    for v in videos:
        stem = os.path.splitext(os.path.basename(v))[0]
        if not os.path.exists(choose_config(stem)):
            print(f"{stem:24s} 설정 파일 없음: {os.path.relpath(choose_config(stem), ROOT)} (건너뜀)")
            continue
        de = door_events(a.events, stem)
        r = run_one(v, choose_config(stem), rules, a.model, a.save, not a.verbose, de[0] if de else None,
                    kpt_filter=not a.no_kpt_filter)
        r = {**r, "events": de[1] if de else "none"}
        rows.append(r)
        fd = "-" if r["first_danger_s"] is None else f"{r['first_danger_s']:.2f}s"
        print(f"{r['video']:24s} {r['config']:34s} {r['events']:22s} {r['det_pct']:6.1f} {r['persons']:7.2f} "
              f"{r['kconf']:7.2f} {r['judged_s']:6.1f} {r['max_level_all']:9d} {r['max_level']:9d} {fd:>7s}  "
              f"{r['reasons']}", flush=True)
    if not rows:
        raise SystemExit("돌린 영상이 없습니다.")
    os.makedirs(os.path.dirname(os.path.abspath(a.csv)), exist_ok=True)
    with open(a.csv, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    ent = [r for r in rows if "entrap" in r["video"] or r["video"].startswith("cam03")]
    nor = [r for r in rows if r["video"].startswith("normal_")]
    if ent:
        print(f"\n끼임 영상 {len(ent)}개 중 위험(3) 감지 {sum(r['max_level'] >= 3 for r in ent)}개")
    if nor:
        print(f"정상 영상 {len(nor)}개 중 위험(3) 오탐: 문 무시 {sum(r['max_level_all'] >= 3 for r in nor)}개 → "
              f"문 닫힌 동안만 {sum(r['max_level'] >= 3 for r in nor)}개 "
              f"(판정 구간이 0초인 영상 {sum(r['judged_s'] == 0 for r in nor)}개)")
        miss = [r["video"] for r in nor if r["events"] == "_default"]
        if miss:
            print(f"  video_events.json 에 없어 _default 를 쓴 정상 영상: {', '.join(miss)}")
    print("저장:", a.csv)


if __name__ == "__main__":
    main()