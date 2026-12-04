"""자세 판정 디버그: run_video.py 와 같은 조건으로 돌리고, 사람마다 왜 그 수준이 나왔는지 숫자로 출력한다.

화면 없이 콘솔에만 찍는다. run_video.py 와 같은 설정·이벤트·모델을 쓴다.

  python debug_pose.py Vision/videos/normal/normal_ride_005.mp4 --config Vision/config/vision_normal.json
  python debug_pose.py 영상.mp4 --config 설정.json --events 이벤트.json --from 5 --to 7
  python debug_pose.py 영상.mp4 --config 설정.json --all      (수준 0 인 프레임도 모두 출력)

출력 한 줄 = 한 프레임의 한 사람
  t      id   수준(안정/순간)  이유  무시여부  hug  기울기 기울기변화  문쪽속도  걸음  bbox
"""

import argparse
import json
import os
import sys

import cv2

import run_video as rv  # 경로 설정과 도우미(load_events, auto_config, vision_path)를 그대로 쓴다
from door_analysis.pipeline import AnalysisPipeline
from door_common.door_geometry import DoorGeometry
from door_common.messages import DeviceEvent, Person, PoseFrame, StateChange, round_kpts
from door_vision.pose_estimator import PoseEstimator
from door_vision.tracker import IouTracker


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("video")
    ap.add_argument("--config")
    ap.add_argument("--rules", default=os.path.join(rv.ROOT, "Analysis", "config", "rules.json"))
    ap.add_argument("--events")
    ap.add_argument("--door", default="closed", choices=["open", "closing", "closed"])
    ap.add_argument("--from", dest="t0", type=float, default=0.0, help="이 시각(초)부터 출력")
    ap.add_argument("--to", dest="t1", type=float, default=1e9, help="이 시각(초)까지 출력")
    ap.add_argument("--all", action="store_true", help="수준 0 인 프레임도 출력")
    a = ap.parse_args()

    a.config = a.config or rv.auto_config(a.video)
    cfg = json.load(open(a.config, encoding="utf-8"))
    rules = json.load(open(a.rules, encoding="utf-8"))
    vc = cfg["vision"]
    door = DoorGeometry.from_config(cfg)
    pose = PoseEstimator(rv.vision_path(vc["pose_model"]), vc.get("input_size"), vc.get("conf_thr", 0.4),
                         vc.get("iou_thr", 0.5), vc.get("max_persons", 5), vc.get("threads", 4))
    tracker = IouTracker()
    cap = cv2.VideoCapture(a.video)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    events = rv.load_events(a.events, a.video)
    door0 = next((v for t0, k, v in events if k == "door" and t0 <= 0), a.door)
    events = [e for e in events if not (e[0] <= 0 and e[1] in ("door", "car"))]
    pl = AnalysisPipeline(door, rules, door_state=door0, car_state="stopped", start_ts=0.0)

    try:
        import onnxruntime as ort
        ort_ver = ort.__version__
    except Exception:
        ort_ver = "?"
    print(f"설정 {a.config}")
    print(f"모델 {vc['pose_model']}  onnxruntime {ort_ver}  floor={'있음' if door.floor else '없음'}  "
          f"ignore={len(door.ignore)}개  문 시작={door0}")
    for e in events:
        print(f"  이벤트 {e[0]:5.2f}s {e[1]}={e[2]}")

    def show(msgs, t):
        for m in msgs:
            if isinstance(m, StateChange):
                print(f"{t:6.2f}s  상태 {m.prev} -> {m.state}  ({m.reason})")

    idx = -1
    kp_conf = rules.get("pose", {}).get("kp_conf", 0.35)
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        idx += 1
        rw = vc.get("resize_width")
        if rw and frame.shape[1] != rw:
            frame = cv2.resize(frame, (rw, int(frame.shape[0] * rw / frame.shape[1])))
        t = idx / fps
        while events and events[0][0] <= t:
            e = events.pop(0)
            print(f"{t:6.2f}s  [이벤트] {e[1]} = {e[2]}")
            show(pl.handle(DeviceEvent(e[0], e[1], e[2])), t)
        raw = pose(frame)
        ids = tracker.update([r.bbox for r in raw])
        persons = [Person(int(i), round(r.score, 3), [round(float(v), 4) for v in r.bbox],
                          round_kpts(r.kpts.tolist())) for i, r in zip(ids, raw)]
        pf = PoseFrame(ts=t, frame_id=idx, persons=persons, img_w=int(frame.shape[1]), img_h=int(frame.shape[0]))
        show(pl.handle(pf), t)
        if not (a.t0 <= t <= a.t1):
            continue
        an = getattr(pl, "pose", None) or getattr(pl, "analyzer", None)
        assessed = {q.track_id: q for q in (pl.last.persons if pl.last else [])}
        for p in persons:
            ign = door.in_ignore(p.keypoints, kp_conf)
            q = assessed.get(p.track_id)
            if q is None and not a.all and not ign:
                continue
            if q is not None and not a.all and q.level == 0 and q.raw_level == 0:
                continue
            hug = None
            st = an.tracks.get(p.track_id) if an is not None and hasattr(an, "tracks") else None
            if st is not None and st.hist:
                hug = getattr(st.hist[-1], "hug", None)
            d = q.debug if q else {}
            print(f"{t:6.2f}s  id{p.track_id:<2d} L{q.level if q else '-'}/{q.raw_level if q else '-'} "
                  f"{','.join(q.reasons) if q else ''}  무시={'예' if ign else '아니오'}  hug={hug}  "
                  f"기울기={d.get('lean')} 변화={d.get('lean_change')} 문쪽속도={d.get('hip_v_to_door')} "
                  f"걸음={d.get('gait_rate')}  bbox={[round(v, 2) for v in p.bbox]}")


if __name__ == "__main__":
    main()
