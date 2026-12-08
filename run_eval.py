#!/usr/bin/env python3
"""전체 시스템 평가 — 이 파일 하나로 [점검 → 단위 테스트(선택) → 영상 end-to-end 시험 → 리포트].

  영상(가상 카메라) → 비전(YOLO-pose) → 해석·상태 머신 → ESP32(st) → 클라우드
  빔·문·카 이벤트를 함께 넣고, 정확도 · 모듈별 시간 · end-to-end 시간을 한 장(EVAL.md)으로 낸다.

PC (하드웨어 없이, 실제 펌웨어를 PC 에서 돌림)
    python run_eval.py                         # 모든 영상
    python run_eval.py --quick                 # 대표 6편만 (약 2분)

Pi + 실제 키트
    python run_eval.py --hw /dev/ttyUSB0 --floor 1                        # 빔은 시나리오 시각, 클라우드 dry
    python run_eval.py --hw /dev/ttyUSB0 --floor 1 --beam gpio:26 --cloud aws --clip s3
    python run_eval.py --hw /dev/ttyUSB0 --floor 1 --depart gpio:20,21    # 출발 버튼을 Pi GPIO 로

기본 구조는 ③ split (자세 해석 별도 프로세스 + SCHED_FIFO, 비전은 4코어 전부). 예전 구조와 비교할 때만 아래처럼:
    python run_eval.py --compare-arch --quick                    # PC·Pi (펌웨어 시뮬레이터)
    python run_eval.py --compare-arch --quick --hw /dev/ttyUSB0 --floor 1
      ① mono  예전 구조 (비전 프로세스 + 안전 루프 하나, 스케줄링 없음)
      ② sched + OS 스케줄링 (안전 루프 코어 0·SCHED_FIFO, 비전 코어 1~3, 클라우드·클립 nice)
      ③ split + 자세 해석을 별도 프로세스로, 안전 루프는 입력이 오면 바로 깸 (기본)
    SCHED_FIFO 는 권한이 필요하다 (e2e/README.md '스케줄링 권한'). 없으면 코어 고정·nice 만 적용된다.

옵션
    --arch A       split(기본) | mono | sched
    --tests        각 팀 단위 테스트(pytest)도 돌려 결과에 넣음
    --esp32 MODE   none | fake | sim | /dev/ttyUSB0  (기본: --hw 가 있으면 그 포트, 없으면 sim, g++ 가 없으면 fake)
    --no-noise     정상 영상에 빔 노이즈를 넣지 않음 (기본은 넣어서 오탐을 잼)
    --show         데모 영상: 실행 중에는 기록만 하고, 끝난 뒤 결과 폴더 demo/<영상>.mp4·.srt 를 만든다
    그 밖의 옵션(--model, --repeat, --threads, --target-floor, --fake-floor-s ...)은 e2e/run_e2e.py 로 그대로 넘어간다.

데모 촬영 (실제 키트·실제 빔, 고른 영상만)
    python run_eval.py --hw /dev/ttyUSB0 --floor 1 --beam gpio:26 --show --no-noise --depart gpio:20,21 \
        Vision/videos/normal/<정상>.mp4 Vision/videos/leash/<위험>.mp4

결과: out/eval/<시각>_<모드>/EVAL.md  (+ results.csv · frames.csv · inputs.csv · events.csv)
자세한 정의는 e2e/README.md.
"""
from __future__ import annotations

import argparse
import glob
import importlib
import json
import os
import platform
import shutil
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(ROOT, "e2e"))

QUICK = ["Vision/videos/leash/cam03_leash_drag.mp4", "Vision/videos/leash/leash_entrap_001.mp4",
         "Vision/videos/lift/lift_entrap_002.mp4", "Vision/videos/scarf/scarf_entrap_001.mp4",
         "Vision/videos/normal/normal_ride_002.mp4", "Vision/videos/normal/normal_hand_001.mp4"]
SUITES = ["common", "Vision", "Analysis", os.path.join("Control", "pi"), "e2e"]


# ---------------------------------------------------------------------- 점검
def preflight(a, esp32: str) -> list:
    """[(항목, 결과, 내용, 꼭 필요)]"""
    rows = []

    def mod(name, need, why):
        try:
            m = importlib.import_module(name)
            rows.append((name, True, getattr(m, "__version__", getattr(m, "VERSION", "")), need))
        except Exception as e:
            rows.append((name, False, f"{why} — {type(e).__name__}", need))

    hw = esp32 not in ("none", "fake", "sim")
    mod("numpy", True, "pip install -r requirements.txt")
    mod("cv2", True, "opencv-python-headless")
    mod("onnxruntime", True, "onnxruntime")
    mod("serial", esp32 not in ("none", "fake"), "pyserial")
    mod("gpiozero", a.beam.startswith("gpio") or (a.depart or "").startswith("gpio"), "gpiozero")
    if a.cloud == "aws":
        mod("awsiot", True, "awsiotsdk")
    if a.clip == "s3":
        mod("boto3", True, "boto3")
    if a.clip != "none":
        rows.append(("ffmpeg", bool(shutil.which("ffmpeg")), shutil.which("ffmpeg") or "sudo apt install ffmpeg", True))
    if esp32.startswith("sim"):
        rows.append(("g++ (펌웨어 시뮬레이터)", bool(shutil.which("g++")), shutil.which("g++") or "sudo apt install g++", True))
    if hw:
        rows.append((f"ESP32 포트 {esp32}", os.path.exists(esp32), "연결 확인" if not os.path.exists(esp32) else "", True))
    if a.cloud == "aws":
        ep = os.environ.get("AWS_IOT_ENDPOINT")
        rows.append(("AWS_IOT_ENDPOINT", bool(ep), ep or "export AWS_IOT_ENDPOINT=...", True))
        thing = os.environ.get("AWS_IOT_THING", "elevator_pi_01")
        cert = os.path.expanduser(os.environ.get("AWS_IOT_CERT_DIR", f"~/.aws-iot/{thing}"))
        rows.append(("AWS 인증서", os.path.isdir(cert), cert, True))
    if a.clip == "s3":
        for k in ("CLIP_BUCKET", "AWS_IOT_CRED_ENDPOINT"):
            rows.append((k, bool(os.environ.get(k)), os.environ.get(k) or f"export {k}=...", True))
    # 모델·영상·설정
    cfg = json.load(open(os.path.join(ROOT, "Vision", "config", "vision_normal.json"), encoding="utf-8"))
    model = a.model or os.path.join(ROOT, "Vision", cfg["vision"]["pose_model"])
    rows.append(("포즈 모델", os.path.exists(model), os.path.relpath(model, ROOT), True))
    vids = [v for v in glob.glob(os.path.join(ROOT, "Vision", "videos", "**", "*.mp4"), recursive=True)
            if os.sep + "raw" + os.sep not in v]
    small = [v for v in vids if os.path.getsize(v) < 10_000]          # git-lfs 포인터만 받은 경우
    rows.append(("영상", bool(vids) and not small, f"{len(vids)}편" + (f", {len(small)}편은 내용 없음(LFS?)" if small else ""),
                 True))
    return rows


# ---------------------------------------------------------------------- 단위 테스트
def run_tests() -> list:
    out = []
    for s in SUITES:
        d = os.path.join(ROOT, s)
        if not os.path.isdir(d):
            continue
        t = time.monotonic()
        p = subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider"], cwd=d,
                           capture_output=True, text=True)
        last = (p.stdout.strip().splitlines() or ["(출력 없음)"])[-1]
        failed = [ln.split(" ")[1] for ln in p.stdout.splitlines() if ln.startswith("FAILED ")]
        out.append((s, p.returncode == 0, last, failed, time.monotonic() - t))
        print(f"  {'OK ' if p.returncode == 0 else 'NG '} {s:12s} {last}", flush=True)
    return out


# ---------------------------------------------------------------------- 메인
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("videos", nargs="*", help="영상·폴더 (기본: Vision/videos 전부)")
    ap.add_argument("--hw", help="실제 ESP32 포트 (예: /dev/ttyUSB0)")
    ap.add_argument("--esp32", help="none | fake | sim | 포트 (기본: --hw > sim > fake)")
    ap.add_argument("--beam", default="scenario", help="scenario | gpio[:핀] | udp[:포트]")
    ap.add_argument("--cloud", choices=("none", "dry", "aws"), help="기본: --hw 이고 AWS_IOT_ENDPOINT 가 있으면 aws, 아니면 dry")
    ap.add_argument("--clip", default="none", choices=("none", "local", "s3"))
    ap.add_argument("--depart", help="실제 ESP32 출발: prompt(기본) | gpio:<select>,<execute>")
    ap.add_argument("--floor", type=int, help="실제 ESP32: 시작 전에 이 층으로 set_floor + reset")
    ap.add_argument("--model", help="포즈 모델 경로 (모델 비교)")
    ap.add_argument("--quick", action="store_true", help="대표 영상 6편만")
    ap.add_argument("--no-noise", action="store_true", help="정상 영상에 빔 노이즈를 넣지 않음")
    ap.add_argument("--tests", action="store_true", help="단위 테스트도 실행")
    ap.add_argument("--skip-check", action="store_true", help="점검에서 빠진 것이 있어도 진행")
    ap.add_argument("--arch", default="split", choices=("mono", "sched", "split"),
                    help="태스크 구조·스케줄링 (기본 split, mono·sched 는 비교용)")
    ap.add_argument("--compare-arch", action="store_true", help="mono·sched·split 을 차례로 돌려 비교 (COMPARE.md)")
    # e2e/run_e2e.py 로 그대로 넘기는 옵션 (값이 있는 옵션은 여기 적어 둬야 값이 영상 경로로 잘못 잡히지 않는다)
    passthru = {"--repeat": int, "--threads": int, "--target-floor": int, "--top-floor": int, "--fw-floors": int,
                "--fake-floor-s": float, "--trip-s": float, "--loop-ms": float, "--limit": int, "--tail-s": float,
                "--vision-cpus": str, "--beam-port": int, "--pose-fifo": int,
                "--show-width": int}
    for opt, typ in passthru.items():
        ap.add_argument(opt, type=typ, help="run_e2e.py 로 넘김")
    ap.add_argument("--beam-invert", action="store_true", help="run_e2e.py 로 넘김")
    ap.add_argument("--show", action="store_true",
                    help="데모 영상: 실행 중에는 기록만, 끝난 뒤 결과 폴더 demo/ 에 mp4·srt")
    a, extra = ap.parse_known_args(argv)
    for opt in passthru:
        v = getattr(a, opt[2:].replace("-", "_"))
        if v is not None:
            extra += [opt, str(v)]
    if a.beam_invert:
        extra.append("--beam-invert")
    if a.show:
        extra.append("--show")
    bad = [v for v in a.videos if not glob.glob(v)]
    if bad:
        ap.error(f"영상·폴더가 아님: {bad} (모르는 옵션이면 --옵션=값 으로 주세요)")

    esp32 = a.esp32 or a.hw or ("sim" if shutil.which("g++") else "fake")
    cloud = a.cloud or ("aws" if a.hw and os.environ.get("AWS_IOT_ENDPOINT") else "dry")
    a.cloud = cloud
    mode = esp32 if esp32 in ("none", "fake", "sim") else "hw"
    out_dir = os.path.join(ROOT, "out", "eval", time.strftime("%Y%m%d_%H%M%S") + f"_{mode}"
                           + ("_compare" if a.compare_arch else (f"_{a.arch}" if a.arch != "split" else "")))
    os.makedirs(out_dir, exist_ok=True)
    print(f"전체 시스템 평가  esp32={esp32}  beam={a.beam}  cloud={cloud}  clip={a.clip}\n결과: "
          f"{os.path.relpath(out_dir, ROOT)}\n", flush=True)

    # 1. 점검
    print("[1/3] 점검", flush=True)
    checks = preflight(a, esp32)
    for name, ok, detail, need in checks:
        print(f"  {'OK ' if ok else ('NG ' if need else '-- ')} {name:24s} {detail}", flush=True)
    missing = [c for c in checks if c[3] and not c[1]]
    if missing and not a.skip_check:
        print("\n꼭 필요한 항목이 빠져 있습니다. 채우거나 --skip-check 로 진행하세요.")
        return 2

    # 2. 단위 테스트
    tests = []
    if a.tests:
        print("\n[2/3] 단위 테스트", flush=True)
        tests = run_tests()
    else:
        print("\n[2/3] 단위 테스트 — 건너뜀 (--tests)", flush=True)

    # 3. e2e
    print("\n[3/3] 영상 end-to-end 시험", flush=True)
    import run_e2e
    videos = a.videos or ([os.path.join(ROOT, v) for v in QUICK] if a.quick else [os.path.join(ROOT, "Vision", "videos")])
    args = videos + ["--esp32", esp32, "--beam", a.beam, "--cloud", cloud, "--clip", a.clip, "--out", out_dir]
    if not a.no_noise:
        args.append("--beam-noise")
    if a.depart:
        args += ["--depart", a.depart]
    if a.floor:
        args += ["--floor", str(a.floor)]
    if a.model:
        args += ["--model", a.model]
    if a.compare_arch:
        return compare_arch(a, args, extra, out_dir, checks, tests, argv)
    rc = run_e2e.main(args + extra + ["--arch", a.arch])

    # EVAL.md = 환경 + 점검 + 단위 테스트 + e2e 리포트
    rep = open(os.path.join(out_dir, "report.md"), encoding="utf-8").read() if os.path.exists(
        os.path.join(out_dir, "report.md")) else "(e2e 리포트 없음)\n"
    head = ["# 전체 시스템 평가", "",
            f"- 일시: {time.strftime('%Y-%m-%d %H:%M')} · 장비: {platform.node()} ({platform.machine()}, "
            f"Python {platform.python_version()})",
            f"- 실행: `python run_eval.py {' '.join(argv if argv is not None else sys.argv[1:])}`",
            f"- git: {git_rev()}", "", "## 0. 점검", "", "| 항목 | 결과 | 내용 |", "|---|---|---|"]
    head += [f"| {n} | {'OK' if ok else ('없음' if need else '-')} | {d} |" for n, ok, d, need in checks]
    if tests:
        head += ["", "## 0-1. 단위 테스트", "", "| 폴더 | 결과 | 요약 | 실패 |", "|---|---|---|---|"]
        head += [f"| {s} | {'OK' if ok else 'NG'} | {last} | {', '.join(f[:3])}{' …' if len(f) > 3 else ''} |"
                 for s, ok, last, f, _ in tests]
    body = rep.replace("# E2E 시험 결과\n", "\n## 0-2. 시험 설정\n", 1)
    text = "\n".join(head) + "\n" + body
    with open(os.path.join(out_dir, "EVAL.md"), "w", encoding="utf-8") as f:
        f.write(text)
    print(f"\n평가 결과: {os.path.relpath(os.path.join(out_dir, 'EVAL.md'), ROOT)}")
    return rc


def compare_arch(a, args, extra, out_dir, checks, tests, argv) -> int:
    """같은 영상·조건으로 ① mono ② sched ③ split 을 차례로 돌리고 COMPARE.md 를 만든다."""
    import run_e2e
    from e2e_report import compare
    if not any(x.startswith("--fake-floor-s") for x in extra) and "--esp32" in args and \
            args[args.index("--esp32") + 1] in ("sim", "fake"):
        extra = extra + ["--fake-floor-s", "3"]
        print("※ 시뮬레이터 한 층 이동을 3 s 로 둠 (이동이 짧으면 DANGER 전에 도착해 위험 경로 시간을 못 잼)", flush=True)
    dirs = {}
    for arch in ("mono", "sched", "split"):
        print(f"\n========== {arch} ==========", flush=True)
        d = os.path.join(out_dir, arch)
        argl = list(args)
        argl[argl.index("--out") + 1] = d
        run_e2e.main(argl + extra + ["--arch", arch])
        dirs[arch] = [d]
    text = compare(dirs)
    head = [f"- 일시: {time.strftime('%Y-%m-%d %H:%M')} · 장비: {platform.node()} ({platform.machine()})",
            f"- 실행: `python run_eval.py {' '.join(argv if argv is not None else sys.argv[1:])}`",
            f"- git: {git_rev()}", ""]
    text = text.replace("\n\n", "\n\n" + "\n".join(head) + "\n", 1)
    with open(os.path.join(out_dir, "COMPARE.md"), "w", encoding="utf-8") as f:
        f.write(text)
    print("\n" + text)
    print(f"비교 결과: {os.path.relpath(os.path.join(out_dir, 'COMPARE.md'), ROOT)}  (구조별 상세: {{mono,sched,split}}/report.md)")
    return 0


def git_rev() -> str:
    try:
        rev = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
        dirty = subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"], cwd=ROOT,
                               capture_output=True, text=True).stdout.strip()
        return rev + (" (수정 있음)" if dirty else "") if rev else "-"
    except Exception:
        return "-"


if __name__ == "__main__":
    sys.exit(main())
