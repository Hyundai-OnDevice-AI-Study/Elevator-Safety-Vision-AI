"""e2e 시험용 비전 프로세스 — 영상 파일을 '카메라'처럼 실시간으로 흘려 포즈를 뽑고, 단계별 시간을 함께 보낸다.

실제 시스템(Vision/door_vision/vision_process.py)과 같은 코드(PoseEstimator·IouTracker·PetDetector)를 같은 순서로 부른다.
다른 점은 단계마다 시간을 재서 PoseFrame 과 함께 보낸다는 것뿐이다.

가상 카메라: 프레임 i 는 t0 + i/fps 에 '찍힌다'(t_cap). 처리가 늦으면 그동안 찍힌 프레임은 버린다(실제 카메라와 같음).
그래서 Pi 가 느리면 처리 프레임 수가 줄고, 그 영향이 정확도·지연에 그대로 드러난다.

부모(run_e2e.py) ↔ 이 프로세스
  ctrl_q → ("start", t0)            t0(monotonic) 부터 재생
           ("cut",)                 영상을 여기서 끝냄 (시험 구간 끝)
           ("clip", key, ts)        danger 클립 예약 (clip_recorder)
           ("stop",)                끝 (남은 클립을 마무리하고 종료)
  out_q  ← ("ready", info)          모델 준비 끝 (첫 호출 준비 운동 포함)
           ("frame", PoseFrame, timing)
           ("end", stats)           영상 끝
           ("clip_done", key, result, encode_s, upload_s)
           ("error", text)
"""
from __future__ import annotations

import os
import queue
import sys
import time
import traceback

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ("common", "Vision", "Analysis", os.path.join("Control", "pi")):
    if os.path.join(ROOT, _d) not in sys.path:
        sys.path.insert(0, os.path.join(ROOT, _d))


def vision_path(p: str) -> str:
    return p if os.path.isabs(p) else os.path.join(ROOT, "Vision", p)


def make_clip_recorder(clip: dict, out_q):
    """clip: {"mode": "local"|"s3", "out_dir":..., "bucket":..., "cred_endpoint":..., "thing":..., "cert_dir":...}"""
    from door_control.clip_recorder import ClipRecorder, S3Uploader, encode_mp4

    times = {}

    def encode(frames, fps, path):
        t = time.monotonic()
        encode_mp4(frames, fps, path)
        times[os.path.basename(path)] = {"encode_s": time.monotonic() - t}

    upload = None
    if clip["mode"] == "s3":
        up = S3Uploader(clip["bucket"], clip["cred_endpoint"], clip["thing"], clip["cert_dir"])

        def upload(path, key):
            t = time.monotonic()
            up(path, key)
            times.setdefault(os.path.basename(path), {})["upload_s"] = time.monotonic() - t

    rec = ClipRecorder(upload=upload, out_dir=clip.get("out_dir"), encode=encode, verbose=False)
    rec._e2e_times = times
    rec._e2e_reported = 0
    return rec


def report_clips(rec, out_q) -> None:
    while rec._e2e_reported < len(rec.done):
        key, result = rec.done[rec._e2e_reported]
        t = rec._e2e_times.get(os.path.basename(key), {})
        out_q.put(("clip_done", key, result, t.get("encode_s"), t.get("upload_s"), time.monotonic()))
        rec._e2e_reported += 1


def vision_worker(video: str, cfg: dict, out_q, ctrl_q, threads: int = 0, warmup: int = 5,
                  clip: dict = None, sched_kw: dict = None, pose_q=None) -> None:
    """sched_kw: 이 프로세스의 스케줄링 (--arch sched/split). pose_q: split 이면 프레임을 자세 해석 프로세스로 보냄."""
    try:
        if sched_kw:
            import e2e_sched as _s
            sched_kw = dict(sched_kw)
            sched_kw["status"] = _s.apply(0, **sched_kw)
        _run(video, cfg, out_q, ctrl_q, threads, warmup, clip, sched_kw, pose_q)
    except Exception:
        out_q.put(("error", traceback.format_exc()))


def pose_worker(cfg: dict, rules: dict, in_q, door_q, out_q, door0: str, sched_kw: dict = None) -> None:
    """[--arch split] 자세 해석(PoseAnalyzer) 전용 프로세스. 비전 → (여기) → 안전 루프.
    문이 열려 있으면 자세 판정을 하지 않는다 (AnalysisPipeline.handle 과 같은 규칙). 문 상태는 안전 루프가 door_q 로 알려 준다."""
    try:
        status = "-"
        if sched_kw:
            import e2e_sched as _s
            status = _s.apply(0, **sched_kw)
        from door_common.door_geometry import DoorGeometry
        from door_analysis.pose_features import PoseAnalyzer
        pa = PoseAnalyzer(DoorGeometry.from_config(cfg), rules.get("pose"))
        door = door0
        out_q.put(("pose_ready", status))
        while True:
            while True:                                         # 문 상태 갱신
                try:
                    door = door_q.get_nowait()
                    if door == "open":
                        pa.reset()
                except queue.Empty:
                    break
            try:
                msg = in_q.get(timeout=0.05)
            except queue.Empty:
                continue
            if msg is None:
                return
            pf, tm = msg
            t_in = time.monotonic()
            if door == "open":
                pa.reset()
                res = (0, [], False, False)
            else:
                a = pa.update(pf, rules.get("pet"))
                res = (a.level, sorted({x for p in a.persons for x in p.reasons if not x.startswith("hold:")}),
                       any(p.flags.get("leaning_on_door") for p in a.persons), a.pet_near_door)
            t_out = time.monotonic()
            tm["hop_ms"] = (t_in - tm["t_sent"]) * 1e3          # 비전 → 자세 프로세스
            tm["pose_ms"] = (t_out - t_in) * 1e3
            tm["t_sent"] = t_out                                # 이후 ipc_ms 는 자세 프로세스 → 안전 루프
            tm["pose_res"] = res
            out_q.put(("frame", pf, tm))
    except Exception:
        out_q.put(("error", traceback.format_exc()))


def _run(video, cfg, out_q, ctrl_q, threads, warmup, clip, sched_kw=None, pose_q=None):
    import cv2

    from door_common.door_geometry import DoorGeometry
    from door_common.messages import Person, PoseFrame, round_kpts, to_json
    from door_vision.pet_detector import PetDetector
    from door_vision.pose_estimator import PoseEstimator
    from door_vision.tracker import IouTracker

    vc = cfg["vision"]
    door = DoorGeometry.from_config(cfg)
    n_threads = threads or vc.get("threads", 4)
    pose = PoseEstimator(vision_path(vc["pose_model"]), vc.get("input_size"), vc.get("conf_thr", 0.4),
                         vc.get("iou_thr", 0.5), vc.get("max_persons", 5), n_threads)
    pet_cfg = cfg.get("pet", {})
    pets = None
    if pet_cfg.get("enabled") and os.path.exists(vision_path(pet_cfg.get("model", ""))):
        pets = PetDetector(vision_path(pet_cfg["model"]), pet_cfg.get("input_size"),
                           pet_cfg.get("conf_thr", 0.35), n_threads)
    tracker = IouTracker()
    rw = vc.get("resize_width")

    cap = cv2.VideoCapture(video)
    if not cap.isOpened():
        raise FileNotFoundError(f"영상을 열 수 없습니다: {video}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    n_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)

    ok, first = cap.read()                                      # 준비 운동: 첫 추론은 느리다
    if not ok:
        raise RuntimeError(f"첫 프레임을 읽지 못함: {video}")
    if rw and first.shape[1] != rw:
        first = cv2.resize(first, (rw, int(first.shape[0] * rw / first.shape[1])))
    for _ in range(warmup):
        pose(first)
        if pets:
            pets(first, door)
    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)

    rec = make_clip_recorder(clip, out_q) if clip else None
    if rec and sched_kw:                                        # 클립 인코딩·업로드는 낮은 우선순위
        import e2e_sched as _s
        _s.apply(rec._worker.native_id, nice=10)
    out_q.put(("ready", {"fps": fps, "n_frames": n_frames, "duration": n_frames / fps if fps else 0.0,
                         "model": os.path.basename(vc["pose_model"]), "threads": n_threads,
                         "pets": pets is not None, "resize_width": rw,
                         "sched": (sched_kw or {}).get("status", "-")}))

    t0 = None
    while t0 is None:                                           # 시작 신호 대기
        msg = ctrl_q.get()
        if msg[0] == "start":
            t0 = msg[1]
        elif msg[0] == "stop":
            cap.release()
            return
    while time.monotonic() < t0:
        time.sleep(0.0005)

    idx, dropped, processed = -1, 0, 0
    last_pets = []
    stopped = cut = False
    while not (stopped or cut):
        # ---------------- 부모 명령 (클립 예약·구간 끝·중지)
        while True:
            try:
                msg = ctrl_q.get_nowait()
            except queue.Empty:
                break
            if msg[0] == "clip" and rec:
                rec.trigger(msg[1], msg[2])
            elif msg[0] == "cut":
                cut = True
            elif msg[0] == "stop":
                stopped = True
        if stopped or cut:
            break

        # ---------------- 가상 카메라: 지금 찍혀 있는 가장 최근 프레임
        t_read0 = time.monotonic()
        target = int((t_read0 - t0) * fps)
        if target <= idx:                                       # 다음 프레임이 아직 안 찍힘 → 기다림
            time.sleep(max(0.0, t0 + (idx + 1) / fps - time.monotonic()))
            target = idx + 1
            t_read0 = time.monotonic()
        skipped = 0
        while idx < target - 1:                                 # 밀린 프레임은 디코딩 없이 버림
            if not cap.grab():
                break
            idx += 1
            skipped += 1
        ok, frame = cap.read()
        if not ok:
            break
        idx += 1
        dropped += skipped
        t_cap = t0 + idx / fps                                  # 이 프레임이 '찍힌' 시각
        t1 = time.monotonic()
        if rw and frame.shape[1] != rw:
            frame = cv2.resize(frame, (rw, int(frame.shape[0] * rw / frame.shape[1])))
        t2 = time.monotonic()
        raw = pose(frame)
        t3 = time.monotonic()
        ids = tracker.update([r.bbox for r in raw])
        t4 = time.monotonic()
        pet_ms = 0.0
        if pets and idx % pet_cfg.get("every_n", 3) == 0:
            last_pets = pets(frame, door)
            pet_ms = (time.monotonic() - t4) * 1e3
        t5 = time.monotonic()
        persons = [Person(int(t), round(r.score, 3), [round(float(v), 4) for v in r.bbox],
                          round_kpts(r.kpts.tolist())) for t, r in zip(ids, raw)]
        pf = PoseFrame(ts=time.monotonic(), frame_id=idx, persons=persons, pets=last_pets,
                       infer_ms=round(pose.last_timing["infer_ms"], 1), source=video,
                       img_w=int(frame.shape[1]), img_h=int(frame.shape[0]))
        to_json(pf)                                             # 실제 시스템의 직렬화(UDP·기록) 비용
        t6 = time.monotonic()
        lt = pose.last_timing
        timing = {"t_cap": t_cap, "t_sent": t6, "skipped": skipped,
                  "wait_ms": (t_read0 - t_cap) * 1e3 if t_read0 > t_cap else 0.0,
                  "decode_ms": (t1 - t_read0) * 1e3, "resize_ms": (t2 - t1) * 1e3,
                  "pre_ms": lt["pre_ms"], "infer_ms": lt["infer_ms"], "post_ms": lt["post_ms"],
                  "track_ms": (t4 - t3) * 1e3, "pet_ms": pet_ms, "msg_ms": (t6 - t5) * 1e3,
                  "vision_ms": (t6 - t_read0) * 1e3}
        (pose_q or out_q).put(("frame", pf, timing) if pose_q is None else (pf, timing))
        processed += 1
        if rec:
            rec.add_frame(frame, t_cap)
            report_clips(rec, out_q)
    cap.release()
    out_q.put(("end", {"processed": processed, "dropped": dropped, "last_idx": idx, "t_end": time.monotonic()}))

    # 영상이 끝나도 클립 예약(post_s)과 중지 신호는 계속 받는다
    while not stopped:
        try:
            msg = ctrl_q.get(timeout=0.05)
        except queue.Empty:
            if rec:
                rec._flush(time.monotonic())
                report_clips(rec, out_q)
            continue
        if msg[0] == "clip" and rec:
            rec.trigger(msg[1], msg[2])
        elif msg[0] == "stop":
            stopped = True
    if rec:
        rec.close()
        report_clips(rec, out_q)
