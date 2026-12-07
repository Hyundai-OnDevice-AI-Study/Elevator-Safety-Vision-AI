"""danger 판단 근거 클립 — 최근 영상을 메모리에 들고 있다가 danger 가 나면 앞뒤를 잘라 S3 에 올린다.

    clips = ClipRecorder(bucket="elevator-clips-<계정ID>", cred_endpoint="xxxx.credentials.iot.ap-northeast-2.amazonaws.com")
    clips.add_frame(frame_bgr, now())                     # 카메라 프레임마다 (내부에서 fps 로 솎음)
    ev = cloud.on_message(m, floor)                       # cloud_link: danger 이벤트에는 clip_key 가 들어 있다
    if ev and "clip_key" in ev:
        clips.trigger(ev["clip_key"], m.ts)               # 이벤트는 이미 보냈고, 클립은 post_s 뒤에 따로 올라간다
    clips.close()

순서: 이벤트(clip_key 포함)를 즉시 보냄 → post_s 동안 계속 녹화 → danger 순간 사진(<클립>.jpg) 업로드
      → ffmpeg 로 mp4(H.264) 인코딩 → S3 업로드.
      인코딩·업로드는 별도 스레드라 add_frame()/trigger() 는 막히지 않는다. 업로드에 실패해도 이벤트는 이미 클라우드에 있다.
버퍼: JPEG 로 압축해 들고 있는다 (640px · 10fps · 15초 ≈ 수 MB). 시간 ts 는 door_common.now() 기준.
권한: Pi 에 AWS 키를 두지 않는다. IoT 인증서로 자격 증명 공급자(role alias)에서 임시 키를 받아 S3 PutObject 만 한다.
필요한 것: sudo apt install ffmpeg / pip install boto3 requests

손으로 시험하기 (영상 파일을 카메라처럼 넣고, --at 초에 danger 가 났다고 가정):
    python -m door_control.clip_recorder --video ../../Vision/videos/leash/cam03_leash_drag.mp4 --at 6 --dry-run
    python -m door_control.clip_recorder --video ... --at 6 --bucket elevator-clips-<계정ID> --cred-endpoint xxxx.credentials.iot...
"""
from __future__ import annotations

import argparse
import calendar
import collections
import os
import queue
import subprocess
import sys
import tempfile
import threading
import time
from typing import Callable, Deque, List, Optional, Tuple

import cv2
import numpy as np

DEFAULTS = {"fps": 10, "pre_s": 3.0, "post_s": 2.0, "width": 640, "jpeg_quality": 80}


def encode_mp4(jpegs: List[bytes], fps: int, out_path: str) -> None:
    """JPEG 프레임들 → 브라우저에서도 재생되는 mp4 (H.264, yuv420p)."""
    cmd = ["ffmpeg", "-loglevel", "error", "-y", "-f", "image2pipe", "-framerate", str(fps), "-i", "-",
           "-c:v", "libx264", "-preset", "veryfast", "-crf", "28", "-pix_fmt", "yuv420p",
           "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2", "-movflags", "+faststart", out_path]
    subprocess.run(cmd, input=b"".join(jpegs), check=True, timeout=120)


class S3Uploader:
    """IoT 자격 증명 공급자로 임시 키를 받아 S3 에 올린다 (키는 만료 5분 전까지 재사용)."""

    def __init__(self, bucket: str, cred_endpoint: str, thing: str, cert_dir: str,
                 role_alias: str = "elevator_clip_upload_alias", region: str = "ap-northeast-2"):
        self.bucket, self.cred_endpoint, self.thing = bucket, cred_endpoint, thing
        self.cert_dir, self.role_alias, self.region = cert_dir, role_alias, region
        self._creds: Optional[dict] = None
        self._expires = 0.0

    def _credentials(self) -> dict:
        import requests
        if self._creds and time.time() < self._expires - 300:
            return self._creds
        r = requests.get(f"https://{self.cred_endpoint}/role-aliases/{self.role_alias}/credentials",
                         headers={"x-amzn-iot-thingname": self.thing}, timeout=10,
                         cert=(os.path.join(self.cert_dir, "device.cert.pem"),
                               os.path.join(self.cert_dir, "device.private.key")))
        r.raise_for_status()
        c = r.json()["credentials"]
        self._creds = c
        self._expires = calendar.timegm(time.strptime(c["expiration"], "%Y-%m-%dT%H:%M:%SZ"))
        return c

    def __call__(self, path: str, key: str) -> None:
        import boto3
        c = self._credentials()
        s3 = boto3.client("s3", region_name=self.region, aws_access_key_id=c["accessKeyId"],
                          aws_secret_access_key=c["secretAccessKey"], aws_session_token=c["sessionToken"])
        ctype = "image/jpeg" if key.endswith(".jpg") else "video/mp4"
        s3.upload_file(path, self.bucket, key, ExtraArgs={"ContentType": ctype})


class ClipRecorder:
    def __init__(self, upload: Optional[Callable[[str, str], None]] = None, out_dir: Optional[str] = None,
                 encode: Callable[[List[bytes], int, str], None] = encode_mp4, verbose: bool = True, **cfg):
        """upload(path, key) 가 None 이면 out_dir 에 저장만 한다 (dry-run)."""
        self.cfg = {**DEFAULTS, **cfg}
        self.upload, self.encode, self.verbose = upload, encode, verbose
        self.out_dir = out_dir or tempfile.gettempdir()
        n = int(self.cfg["fps"] * (self.cfg["pre_s"] + self.cfg["post_s"]) * 1.5)
        self.buf: Deque[Tuple[float, bytes]] = collections.deque(maxlen=n)
        self.pending: List[Tuple[str, float]] = []           # (key, 이벤트 시각) — post_s 를 기다리는 중
        self.done: List[Tuple[str, str]] = []                # (key, 결과) 기록
        self.snapshots: List[Tuple[str, str]] = []           # (사진 key, 결과)
        self._last_ts: Optional[float] = None
        self._jobs: "queue.Queue[Optional[Tuple[str, List[bytes]]]]" = queue.Queue()
        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()

    def _log(self, text: str) -> None:
        if self.verbose:
            print(f"[clip] {text}")

    # ------------------------------------------------------------ 카메라·안전 루프에서 부르는 쪽
    def add_frame(self, img: np.ndarray, ts: float) -> None:
        c = self.cfg
        if self._last_ts is None or ts - self._last_ts >= 1.0 / c["fps"] - 1e-6:
            self._last_ts = ts
            if img.shape[1] > c["width"]:
                img = cv2.resize(img, (c["width"], int(img.shape[0] * c["width"] / img.shape[1])))
            ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, c["jpeg_quality"]])
            if ok:
                self.buf.append((ts, jpg.tobytes()))
        self._flush(ts)

    def trigger(self, key: str, event_ts: float) -> None:
        """danger 가 난 시각(now() 기준)과 올릴 위치. post_s 가 지나면 앞뒤를 잘라 보낸다."""
        self.pending.append((key, event_ts))
        self._log(f"녹화 예약 {key} (뒤 {self.cfg['post_s']:.0f}s 더 기다림)")

    def close(self, timeout: float = 60.0) -> None:
        """기다리던 클립을 지금까지 있는 프레임으로 보내고, 작업이 끝날 때까지 기다린다."""
        self._flush(float("inf"))
        self._jobs.put(None)
        self._worker.join(timeout)

    def _flush(self, now_ts: float) -> None:
        c, keep = self.cfg, []
        for key, t in self.pending:
            if now_ts >= t + c["post_s"]:
                win = [(ts, j) for ts, j in self.buf if t - c["pre_s"] <= ts <= t + c["post_s"]]
                snap = min(win, key=lambda x: abs(x[0] - t))[1] if win else None   # danger 순간 프레임
                self._jobs.put((key, [j for _, j in win], snap))
            else:
                keep.append((key, t))
        self.pending = keep

    # ------------------------------------------------------------ 인코딩·업로드 스레드
    def _snapshot(self, key: str, jpg: bytes) -> None:
        """대시보드 미리보기용 사진 (<클립>.jpg). 영상보다 먼저, 따로 올린다 (실패해도 영상은 계속)."""
        skey = key[:-4] + ".jpg" if key.endswith(".mp4") else key + ".jpg"
        path = os.path.join(self.out_dir, os.path.basename(skey))
        try:
            with open(path, "wb") as f:
                f.write(jpg)
            if self.upload is not None:
                self.upload(path, skey)
                os.remove(path)
            self.snapshots.append((skey, "uploaded" if self.upload else path))
        except Exception as e:
            self.snapshots.append((skey, f"error: {e}"))
            self._log(f"사진 실패 {skey}: {e}")

    def _run(self) -> None:
        while True:
            job = self._jobs.get()
            if job is None:
                break
            key, frames, snap = job
            if snap is not None:
                self._snapshot(key, snap)
            if not frames:
                self.done.append((key, "no_frames"))
                self._log(f"프레임 없음 {key}")
                continue
            path = os.path.join(self.out_dir, os.path.basename(key))
            try:
                t0 = time.time()
                self.encode(frames, self.cfg["fps"], path)
                size = os.path.getsize(path) / 1e6
                if self.upload is None:
                    self.done.append((key, path))
                    self._log(f"저장 {path} ({len(frames)}프레임, {size:.1f} MB, {time.time() - t0:.1f}s)")
                    continue
                self.upload(path, key)
                os.remove(path)
                self.done.append((key, "uploaded"))
                self._log(f"업로드 s3://…/{key} ({len(frames)}프레임, {size:.1f} MB, {time.time() - t0:.1f}s)")
            except Exception as e:                          # 실패해도 이벤트는 이미 클라우드에 있음
                self.done.append((key, f"error: {e}"))
                self._log(f"실패 {key}: {e}")


# ---------------------------------------------------------------- 손으로 시험
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="danger 클립 시험 (영상 파일을 카메라처럼 넣음)")
    ap.add_argument("--video", required=True)
    ap.add_argument("--at", type=float, required=True, help="danger 가 났다고 가정할 영상 시각 (초)")
    ap.add_argument("--thing", default=os.environ.get("AWS_IOT_THING", "elevator_pi_01"))
    ap.add_argument("--cert-dir", default=os.environ.get("AWS_IOT_CERT_DIR"))
    ap.add_argument("--bucket", default=os.environ.get("CLIP_BUCKET"))
    ap.add_argument("--cred-endpoint", default=os.environ.get("AWS_IOT_CRED_ENDPOINT"))
    ap.add_argument("--dry-run", action="store_true", help="업로드 없이 현재 폴더에 mp4 저장")
    a = ap.parse_args(argv)

    from .cloud_link import clip_key
    upload = None
    if not a.dry_run:
        if not (a.bucket and a.cred_endpoint):
            ap.error("--bucket 과 --cred-endpoint 가 필요합니다 (--dry-run 이면 생략 가능)")
        upload = S3Uploader(a.bucket, a.cred_endpoint, a.thing,
                            os.path.expanduser(a.cert_dir or f"~/.aws-iot/{a.thing}"))
    rec = ClipRecorder(upload=upload, out_dir=os.getcwd())
    cap = cv2.VideoCapture(a.video)
    if not cap.isOpened():
        ap.error(f"영상을 열 수 없습니다: {a.video}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    event_ms = int(time.time() * 1000)
    key = clip_key(a.thing, f"{a.thing}-{event_ms}", event_ms)
    idx, fired = 0, False
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        t = idx / fps                                         # 영상 시각을 시계로 씀
        rec.add_frame(frame, t)
        if not fired and t >= a.at:
            rec.trigger(key, t)
            fired = True
        idx += 1
    rec.close()
    print(rec.done)
    return 0


if __name__ == "__main__":
    sys.exit(main())
