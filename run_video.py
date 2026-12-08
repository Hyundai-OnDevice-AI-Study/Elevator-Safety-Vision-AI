"""노트북에서 영상 하나를 골라 비전 → 해석 → 상태 머신 결과를 화면으로 본다 (통합 확인용).

  python run_video.py Vision/videos/leash/leash_entrap_001.mp4          # 설정·가짜 이벤트 자동 선택
  python run_video.py Vision/videos/leash/cam03_leash_drag.mp4 --events cam03
  python run_video.py <영상> --config Vision/config/vision_cam03_leash_drag.json --door open --car stopped --events none
  python run_video.py <영상> --events '[[0.6,"door","closing"],[1.25,"door","closed"],[4.0,"beam","broken",0.2]]'
  python run_video.py <영상> --events my_events.json                    # [[초, kind, value], ...] 파일
  python run_video.py <영상> --save out/result.mp4          # 화면 없이 결과 영상만 저장
  python run_video.py <영상> --realtime                     # Pi 처럼 처리가 느리면 프레임을 버림

화면
  - 사람 뼈대: 자세 수준 색 (초록 NORMAL / 노랑 OBSERVE / 주황 CAUTION / 빨강 DANGER), 손목에 L/R 표시
  - 자홍 선: 문틈, 하늘색: 버튼 패널, 주황색: 무시 영역(거울)
  - 아래 띠: 상태 머신 상태, 문·카·빔 상태, 판단 근거, 최근에 나간 제어 명령, 이벤트 타임라인
    빔 표시(1개): 빨강 = 지금 끊김, 주황 = 끊김 래치 중(관리자 리셋 r 까지 상태 머신이 끼임으로 봄), 회색 = 이어짐

키
  space 일시정지/재생   d 한 프레임 앞으로(일시정지 중)   q / ESC 종료   s 현재 화면 png 저장
  o 문 열림   c 문 닫힘   m 카 이동/정지 바꾸기   r 관리자 리셋        (문·카 이벤트를 손으로 넣기)
  b (또는 t) 빔 끊김/이어짐

문·카·빔 상태는 영상만으로 알 수 없으므로 가짜 이벤트를 영상 시각(초)에 맞춰 넣는다.
  --events 생략 : Analysis/config/scenarios/video_events.json 에서 영상 이름(없으면 _default)의 이벤트
  --events none : 이벤트 없음 (--door/--car 시작 상태 + 키 입력만)
  --events JSON 문자열 / .json 파일 / labels.json 의 name(예: cam03)
  항목은 [초, kind, value]. 빔은 [초, "beam", "broken", 지속초] 로 쓰면 지속초 뒤 unbroken 이 자동으로 붙는다
  (예전 "top"|"bottom" 도 같은 빔 하나로 받음).
ESP32 로 보내는 상태(st)에 장치가 따라 움직이는 것도 흉내 낸다 (--no-follow 로 끔):
이동 중 st=danger → 카 stopped → 출발층 복귀(rescue start, moving, stopped, 문 open, rescue done). 문은 r(관리자 리셋)까지 열어 둠.
--config 생략 시 Vision/config/vision_<영상이름>*.json (lift_* 는 vision_lift_a.json), 없으면 vision_cam03_leash_drag.json.
카메라 구도가 다른 영상은 Vision/tools/draw_door_line.py 로 설정 파일을 먼저 만든다.
"""
import argparse
import json
import os
import sys
import time
from collections import deque

ROOT = os.path.dirname(os.path.abspath(__file__))
for _d in ("common", "Vision", "Analysis"):
    if os.path.join(ROOT, _d) not in sys.path:
        sys.path.insert(0, os.path.join(ROOT, _d))

import cv2  # noqa: E402

from door_analysis.pipeline import AnalysisPipeline  # noqa: E402
from door_analysis.state import ESP32_STATE  # noqa: E402
from door_common import keypoints as K  # noqa: E402
from door_common.door_geometry import DoorGeometry  # noqa: E402
from door_common.messages import ActionCommand, DeviceEvent, Person, PoseFrame, StateChange, round_kpts  # noqa: E402
from door_vision.draw import draw_overlay  # noqa: E402
from door_vision.pose_estimator import PoseEstimator  # noqa: E402
from door_vision.tracker import IouTracker  # noqa: E402
from door_vision.kpt_filter import KeypointFilter  # noqa: E402

STATE_COLORS = {"DOOR_OPEN": (170, 170, 170), "MONITORING": (80, 200, 80), "WARNING": (0, 200, 255),
                "SLOW_OBSERVE": (0, 80, 255), "DANGER_MOVING": (0, 0, 255),
                "FAULT": (255, 128, 0)}
LABELS = os.path.join(ROOT, "Analysis", "config", "scenarios", "labels.json")
VIDEO_EVENTS = os.path.join(ROOT, "Analysis", "config", "scenarios", "video_events.json")
CFG_DIR = os.path.join(ROOT, "Vision", "config")


def vision_path(p: str) -> str:
    """비전 설정 안의 상대 경로는 Vision/ 기준."""
    return p if os.path.isabs(p) else os.path.join(ROOT, "Vision", p)


def stem(video: str) -> str:
    return os.path.splitext(os.path.basename(video))[0]


def auto_config(video: str) -> str:
    """영상 이름에 맞는 비전 설정 (문틈 좌표가 영상마다 다름)."""
    name = stem(video)
    cands = [os.path.join(CFG_DIR, f"vision_{name}.json")]
    cands += sorted(os.path.join(CFG_DIR, f) for f in os.listdir(CFG_DIR) if f.startswith(f"vision_{name}_"))
    if name.startswith("lift_"):
        cands.append(os.path.join(CFG_DIR, "vision_lift_a.json"))
    if name.startswith("normal_"):
        return os.path.join(CFG_DIR, "vision_normal.json")
    cands.append(os.path.join(CFG_DIR, "vision_cam03_leash_drag.json"))
    return next(c for c in cands if os.path.exists(c))


def expand_events(evs):
    """[t, "beam", "broken", dur] → broken @t, unbroken @t+dur. 그 밖은 그대로."""
    out = []
    for e in evs:
        t, kind, value = float(e[0]), e[1], e[2]
        if kind == "beam" and value in ("broken", "top", "bottom"):
            dur = float(e[3]) if len(e) > 3 else 0.1
            out += [[t, "beam", "broken"], [t + dur, "beam", "unbroken"]]
        else:
            out.append([t, kind, value])
    return sorted(out, key=lambda e: e[0])


def load_events(arg, video: str):
    if arg is None:                                           # 영상 이름으로 video_events.json 에서 찾기
        table = json.load(open(VIDEO_EVENTS, encoding="utf-8"))
        key = stem(video) if stem(video) in table else "_default"
        print(f"가짜 이벤트: {os.path.relpath(VIDEO_EVENTS, ROOT)} [{key}]")
        return expand_events(table[key])
    if arg.lower() == "none":
        return []
    if arg.strip().startswith("["):
        return expand_events(json.loads(arg))
    if os.path.exists(arg):
        return expand_events(json.load(open(arg, encoding="utf-8")))
    for item in json.load(open(LABELS, encoding="utf-8")):
        if item["name"] == arg or item["name"].startswith(arg):
            return expand_events(item.get("device_events", []))
    raise SystemExit(f"--events: JSON·파일도 아니고 labels.json 에 '{arg}' 도 없습니다")


def text(img, s, org, scale, col, th=1):
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), th + 3, cv2.LINE_AA)
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, scale, col, th, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser(description="영상으로 비전·해석·상태 머신 결과 보기")
    ap.add_argument("video", help="테스트할 영상 경로 (예: Vision/videos/leash/leash_entrap_001.mp4)")
    ap.add_argument("--config", help="비전 설정 (모델·문틈 좌표). 기본: 영상 이름으로 자동 선택")
    ap.add_argument("--rules", default=os.path.join(ROOT, "Analysis", "config", "rules.json"))
    ap.add_argument("--door", default="closed", choices=["open", "closing", "closed"], help="시작할 때 문 상태")
    ap.add_argument("--car", default="stopped", choices=["stopped", "moving"], help="시작할 때 카 상태")
    ap.add_argument("--events", help='시각별 가짜 이벤트: JSON [[초, kind, value], ...] / .json 파일 / labels.json name / '
                                     'none. 생략하면 video_events.json 에서 영상 이름으로')
    ap.add_argument("--no-follow", action="store_true", help="ESP32 상태(st)에 장치가 따라 움직이는 흉내 끄기")
    ap.add_argument("--follow-s", type=float, default=0.8, help="출발층 도착 뒤 문이 열릴 때까지 초")
    ap.add_argument("--realtime", action="store_true", help="처리가 느리면 프레임을 버림 (Pi 재현). 기본은 모든 프레임 처리")
    ap.add_argument("--width", type=int, default=1280, help="화면 폭")
    ap.add_argument("--save", help="화면 대신 결과 영상(mp4) 저장")
    ap.add_argument("--smoothed", action="store_true", help="판정에 쓴 스무딩 키포인트로 뼈대 그리기 (원래 값은 얇은 회색)")
    ap.add_argument("--no-kpt-filter", action="store_true", help="튀는 관절 거르기 끄기 (비교용)")
    a = ap.parse_args()
    a.config = a.config or auto_config(a.video)

    cfg = json.load(open(a.config, encoding="utf-8"))
    rules = json.load(open(a.rules, encoding="utf-8")) if os.path.exists(a.rules) else {}
    vc = cfg["vision"]
    door = DoorGeometry.from_config(cfg)
    pose = PoseEstimator(vision_path(vc["pose_model"]), vc.get("input_size"), vc.get("conf_thr", 0.4),
                         vc.get("iou_thr", 0.5), vc.get("max_persons", 5), vc.get("threads", 4))
    tracker = IouTracker()
    kfilter = KeypointFilter({**(vc.get("kpt_filter") or {}), **({"enabled": False} if a.no_kpt_filter else {})})
    cap = cv2.VideoCapture(a.video)
    if not cap.isOpened():
        raise SystemExit(f"영상을 열 수 없습니다: {a.video}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    n_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
    events = load_events(a.events, a.video)
    door0 = next((v for t0, k, v in events if k == "door" and t0 <= 0), a.door)
    car0 = next((v for t0, k, v in events if k == "car" and t0 <= 0), a.car)
    events = [e for e in events if not (e[0] <= 0 and e[1] in ("door", "car"))]   # 시작 상태로 이미 반영
    timeline = list(events)                                   # 화면 아래 타임라인용 (follow 로 추가되는 것 포함)
    pl = AnalysisPipeline(door, rules, door_state=door0, car_state=car0, start_ts=0.0)
    dev = {"door": door0, "car": car0, "beam": "unbroken"}
    duration = n_frames / fps if n_frames else 0.0
    actions = deque(maxlen=5)
    log_lines = []

    esp_st = ["normal"]                                      # ESP32 로 보내는 st (normal|warning|danger)

    def feed(msgs, t):
        for m in msgs:
            if isinstance(m, StateChange):
                line = f"{t:6.2f}s  {m.prev} -> {m.state}  ({m.reason})"
                print(line)
                log_lines.append(line)
                st = ESP32_STATE.get(m.state, "normal")
                if st != esp_st[0]:
                    esp_st[0] = st
                    actions.append(f"{t:5.2f}s esp32 st={st}")
                    print(f"{'':10s}└ ESP32 st = {st}")
                    if st == "danger" and dev["car"] == "moving" and not a.no_follow:   # 가짜 ESP32 의 반응
                        follow = [[t + 0.05, "car", "stopped"], [t + 0.1, "rescue", "start"],
                                  [t + 0.2, "car", "moving"], [t + 2.2, "car", "stopped"],
                                  [t + 2.2 + a.follow_s, "door", "open"], [t + 2.3 + a.follow_s, "rescue", "done"]]
                        for f in follow:
                            events.append(f)
                            timeline.append(f)
                            print(f"{'':10s}  (가짜 ESP32: {f[0]:.2f}s 에 {f[1]} = {f[2]})")
                        events.sort(key=lambda e: e[0])
            elif isinstance(m, ActionCommand):
                extra = " ".join(f"{k}={v}" for k, v in m.params.items() if k != "text")
                actions.append(f"{t:5.2f}s {m.target} {m.action} {extra}".rstrip())
                print(f"{'':10s}└ {m.target} {m.action} {extra}")

    def device(kind, value, t):
        if kind == "beam":
            st = value.rpartition("_")[2]                    # broken / unbroken (예전 top_blocked 등도)
            dev["beam"] = "broken" if st in ("broken", "blocked") else "unbroken"
        elif kind in ("door", "car"):
            dev[kind] = value
        print(f"{t:6.2f}s  [이벤트] {kind} = {value}")
        feed(pl.handle(DeviceEvent(t, kind, value)), t)

    writer = None
    if a.save:
        os.makedirs(os.path.dirname(os.path.abspath(a.save)) or ".", exist_ok=True)
    else:
        cv2.namedWindow("run_video", cv2.WINDOW_AUTOSIZE)
    print(f"영상 {a.video}  {n_frames}프레임 {fps:.0f}fps  설정 {os.path.relpath(a.config, ROOT)}")
    print("키: space 정지/재생, d 한 프레임, o/c 문 열림/닫힘, m 카 이동/정지, t/b 위/아래 빔, r 리셋, s png, q 종료")
    for e in events:
        print(f"  예정 {e[0]:5.2f}s  {e[1]} = {e[2]}")

    idx, paused, step_once, wall0 = -1, False, False, time.monotonic()
    frame = None
    while True:
        if not paused or step_once or frame is None:
            step_once = False
            if a.realtime and idx >= 0:                       # 늦어진 만큼 프레임 버리기
                target = int((time.monotonic() - wall0) * fps)
                while idx < target - 1 and cap.grab():
                    idx += 1
            ok, frame = cap.read()
            if not ok:
                break
            idx += 1
            rw = vc.get("resize_width")                       # 비전 프로세스와 같은 입력 크기
            if rw and frame.shape[1] != rw:
                frame = cv2.resize(frame, (rw, int(frame.shape[0] * rw / frame.shape[1])))
            t = idx / fps                                     # 영상 시간 기준 (처리 속도와 무관)
            while events and events[0][0] <= t:
                e = events.pop(0)
                device(e[1], e[2], e[0])
            t_inf = time.perf_counter()
            raw = pose(frame)
            ids = tracker.update([r.bbox for r in raw])
            kps = kfilter(ids, [r.bbox for r in raw], [r.kpts for r in raw], idx, int(frame.shape[1]), int(frame.shape[0]))
            persons = [Person(int(i), round(r.score, 3), [round(float(v), 4) for v in r.bbox],
                              round_kpts(k.tolist())) for i, r, k in zip(ids, raw, kps)]
            pf = PoseFrame(ts=t, frame_id=idx, persons=persons, infer_ms=(time.perf_counter() - t_inf) * 1000,
                           source=a.video, img_w=int(frame.shape[1]), img_h=int(frame.shape[0]))
            feed(pl.handle(pf), t)

            # ---- 그리기
            vis = draw_overlay(frame, pf, door, assessment=pl.last, smoothed=a.smoothed)
            h, w = vis.shape[:2]
            for p in pf.persons:
                for name, i in (("L", K.L_WRIST), ("R", K.R_WRIST)):
                    x, y, c = p.keypoints[i]
                    if c >= 0.35:
                        text(vis, name, (int(x * w) + 6, int(y * h)), 0.6, (0, 255, 255), 2)
            scale = a.width / w
            vis = cv2.resize(vis, (a.width, int(h * scale)))
            bar = 30 + 22 * actions.maxlen                    # 영상 아래에 붙이는 정보 띠 (영상을 가리지 않게)
            tl_h = 46                                         # 이벤트 타임라인 높이
            vis = cv2.copyMakeBorder(vis, 0, bar + 40 + tl_h, 0, 0, cv2.BORDER_CONSTANT, value=(0, 0, 0))
            H, W = vis.shape[:2]
            y0 = H - tl_h - bar                               # 정보 띠 기준선
            st = pl.state
            cv2.rectangle(vis, (0, int(h * scale) - 6), (W, int(h * scale)), STATE_COLORS[st], -1)
            text(vis, f"{st}", (10, y0 - 12), 0.9, STATE_COLORS[st], 2)
            reasons = sorted({x for p in pl.last.persons for x in p.reasons if not x.startswith("hold")}) if pl.last else []
            text(vis, f"t={t:5.2f}s  door={dev['door']}  car={dev['car']}  pose={pl.last.level_name if pl.last else '-'}  "
                      f"{','.join(reasons)[:60]}", (260, y0 - 14), 0.5, (255, 255, 255))
            # 빔 표시: 빨강 끊김, 주황 래치 중(관리자 리셋까지 상태 머신이 끼임으로 봄), 회색 이어짐
            latched = bool(pl.sm.beam_hits(t))
            cx, cy = W - 170, y0 + 20
            col = (0, 0, 255) if dev["beam"] == "broken" else (0, 140, 255) if latched else (90, 90, 90)
            cv2.circle(vis, (cx, cy), 11, col, -1)
            text(vis, "latched" if latched else dev["beam"], (cx + 15, cy + 5), 0.5,
                 col if col != (90, 90, 90) else (200, 200, 200))
            text(vis, "BEAM", (W - 230, y0 + 25), 0.5, (200, 200, 200))
            for j, s in enumerate(actions):
                text(vis, s, (10, y0 + 18 + 22 * j), 0.5, (200, 200, 200))
            # 이벤트 타임라인: 영상 전체 길이 위에 이벤트 눈금 + 현재 위치
            if duration > 0:
                x0, x1, ty = 10, W - 10, H - tl_h + 14
                cv2.line(vis, (x0, ty), (x1, ty), (120, 120, 120), 2)
                px = lambda tt: int(x0 + (x1 - x0) * min(max(tt / duration, 0.0), 1.0))
                kind_col = {"door": (255, 0, 255), "car": (255, 200, 0), "beam": (0, 0, 255),
                            "operator": (0, 255, 0), "fault": (255, 128, 0)}
                last_x = -999
                for tt, kind, value in sorted(timeline, key=lambda e: e[0]):
                    if kind == "beam" and value.endswith(("unbroken", "_clear")):
                        continue
                    x = px(tt)
                    done = tt <= t
                    cv2.line(vis, (x, ty - 8), (x, ty + 8), kind_col.get(kind, (255, 255, 255)), 2)
                    if x - last_x > 70:                       # 겹치면 글자 생략
                        lab = "x" if kind == "beam" else value
                        text(vis, f"{kind[:4]}:{lab}", (x + 2, ty + 24), 0.38,
                             kind_col.get(kind, (255, 255, 255)) if not done else (130, 130, 130))
                        last_x = x
                cv2.circle(vis, (px(t), ty), 6, (255, 255, 255), -1)
            if writer is None and a.save:
                writer = cv2.VideoWriter(a.save, cv2.VideoWriter_fourcc(*"mp4v"), fps, (vis.shape[1], H))
            if writer is not None:
                writer.write(vis)

        if a.save:
            continue
        cv2.imshow("run_video", vis)
        wait = 0 if paused else max(1, int(1000 * ((idx + 1) / fps - (time.monotonic() - wall0))))
        key = cv2.waitKey(wait if not paused else 30) & 0xFF
        if key in (ord("q"), 27):
            break
        elif key == ord(" "):
            paused = not paused
            if not paused:
                wall0 = time.monotonic() - (idx + 1) / fps
        elif key == ord("d") and paused:
            step_once = True                                  # 일시정지 상태에서 한 프레임만 진행
        elif key == ord("o"):
            device("door", "open", t)
        elif key == ord("c"):
            device("door", "closed", t)
        elif key == ord("m"):
            device("car", "stopped" if dev["car"] == "moving" else "moving", t)
        elif key == ord("r"):
            device("operator", "reset", t)
        elif key in (ord("t"), ord("b")):
            device("beam", "unbroken" if dev["beam"] == "broken" else "broken", t)
        elif key == ord("s"):
            path = os.path.abspath(f"run_video_{idx:05d}.png")
            cv2.imwrite(path, vis)
            print("저장:", path)
    cap.release()
    if writer is not None:
        writer.release()
        print("결과 영상:", a.save)
    else:
        cv2.destroyAllWindows()
    print(f"\n최종 상태 {pl.state}")


if __name__ == "__main__":
    main()
