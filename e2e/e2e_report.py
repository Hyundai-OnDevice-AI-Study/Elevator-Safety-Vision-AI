#!/usr/bin/env python3
"""e2e 결과 폴더(들)을 표로 정리한다 — 정확도, 모듈별 시간, end-to-end 시간.

  python e2e/e2e_report.py out/e2e/20261204_101500_hw                # 한 번 돌린 결과
  python e2e/e2e_report.py out/e2e/*_hw --out report_hw.md           # 여러 번 돌린 결과를 합쳐서
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from typing import Dict, List, Optional


def read_csv(path: str) -> List[Dict[str, str]]:
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def num(v) -> Optional[float]:
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def pct(xs: List[float], p: float) -> float:
    xs = sorted(xs)
    if len(xs) == 1:
        return xs[0]
    k = (len(xs) - 1) * p / 100.0
    lo = int(k)
    hi = min(lo + 1, len(xs) - 1)
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def stats(xs: List[float]) -> Optional[dict]:
    xs = [x for x in xs if x is not None]
    if not xs:
        return None
    return {"n": len(xs), "mean": sum(xs) / len(xs), "p50": pct(xs, 50), "p95": pct(xs, 95), "max": max(xs)}


def fmt(v, d=1) -> str:
    return "-" if v is None else f"{v:.{d}f}"


def stat_row(label: str, xs: List[Optional[float]], d=1, note="") -> str:
    s = stats(xs)
    if not s:
        return f"| {label} | 0 | - | - | - | - | {note} |"
    return (f"| {label} | {s['n']} | {fmt(s['mean'], d)} | {fmt(s['p50'], d)} | {fmt(s['p95'], d)} | "
            f"{fmt(s['max'], d)} | {note} |")


STAT_HEAD = "| 항목 | n | 평균 | p50 | p95 | 최대 | 설명 |\n|---|---:|---:|---:|---:|---:|---|"


def report(dirs: List[str]) -> str:
    results, frames, inputs, runs = [], [], [], []
    for d in dirs:
        results += [r for r in read_csv(os.path.join(d, "results.csv")) if not r.get("error")]
        frames += read_csv(os.path.join(d, "frames.csv"))
        inputs += read_csv(os.path.join(d, "inputs.csv"))
        p = os.path.join(d, "run.json")
        if os.path.exists(p):
            runs.append(json.load(open(p, encoding="utf-8")))
    out = ["# E2E 시험 결과", ""]
    if runs:
        r0 = runs[0]
        out.append(f"- 실행: {', '.join(os.path.basename(d.rstrip('/')) for d in dirs)} · 장비 {r0.get('host')} "
                   f"({r0.get('machine')})")
        out.append(f"- 설정: esp32={r0.get('esp32')} · beam={r0.get('beam')} · beam_noise={r0.get('beam_noise')} · "
                   f"cloud={r0.get('cloud')} · clip={r0.get('clip')} · loop={r0.get('loop_ms')} ms")
        if r0.get("arch"):
            sch = r0.get("sched") or {}
            out.append(f"- 구조: {r0.get('arch')} · 비전 코어 {r0.get('vision_cpus')} · "
                       + " · ".join(f"{k} {v}" for k, v in sch.items())
                       + (f" · 자세 해석 {results[0].get('sched_pose')}" if results and results[0].get("sched_pose") else ""))
    if results:
        models = sorted({r.get("model", "") for r in results})
        out.append(f"- 모델: {', '.join(models)} · 스레드 {results[0].get('threads')} · 시험 {len(results)}회")
    out.append("")

    # ------------------------------------------------------------------ 정확도
    out += ["## 1. 정확도 (영상 단위)", "",
            "끼임 영상(entrap·drag)은 DANGER_MOVING 이 나와야 맞고(TP), 정상 영상은 나오면 오탐(FP)이다.", "",
            "| 분류 | 시험 | TP | FN | FP | TN | 감속(SLOW) 포함 |", "|---|---:|---:|---:|---:|---:|---:|"]
    cats = sorted({r["category"] for r in results})
    tot = {"TP": 0, "FN": 0, "FP": 0, "TN": 0}
    for c in cats:
        rs = [r for r in results if r["category"] == c]
        cnt = {k: sum(1 for r in rs if r.get("outcome") == k) for k in tot}
        for k in tot:
            tot[k] += cnt[k]
        slow = sum(1 for r in rs if r.get("slow") == "1")
        out.append(f"| {c} | {len(rs)} | {cnt['TP']} | {cnt['FN']} | {cnt['FP']} | {cnt['TN']} | {slow} |")
    out.append(f"| **전체** | {len(results)} | {tot['TP']} | {tot['FN']} | {tot['FP']} | {tot['TN']} | |")
    na = [r["video"] for r in results if r.get("outcome") == "NA"]
    if na:
        out.append(f"\n평가 제외 {len(na)}편 (빔 노이즈를 넣을 '문 닫힘' 구간이 없음): {', '.join(na)}")
    out.append("")
    tp, fn, fp, tn = tot["TP"], tot["FN"], tot["FP"], tot["TN"]

    def ratio(a, b):
        return f"{a / b * 100:.1f}% ({a}/{b})" if b else "-"
    out += [f"- 재현율(끼임을 잡은 비율): {ratio(tp, tp + fn)}",
            f"- 특이도(정상을 정상으로 둔 비율): {ratio(tn, tn + fp)}",
            f"- 정밀도(danger 중 진짜 끼임): {ratio(tp, tp + fp)}",
            f"- 정확도: {ratio(tp + tn, tp + tn + fp + fn)}", ""]
    dd = [num(r.get("detect_delay_s")) for r in results if r.get("outcome") == "TP"]
    if stats(dd):
        s = stats(dd)
        out.append(f"- 감지 시간(빔 끊김 → DANGER 결정, 영상 속 행동 포함): 평균 {s['mean']:.2f}s · p50 {s['p50']:.2f}s · "
                   f"최대 {s['max']:.2f}s (n={s['n']})")
    warn = [num(r.get("vision_warn_s")) for r in results if r.get("label") == "normal"]
    if stats(warn):
        n_warn = sum(1 for x in warn if x and x > 0)
        out.append(f"- 정상 영상에서 비전 단독 WARNING(Pi 경보만): {n_warn}/{len(warn)}편, 평균 {stats(warn)['mean']:.2f}s")
    bad = [r for r in results if r.get("outcome") in ("FN", "FP")]
    if bad:
        out += ["", "틀린 영상:", "", "| 영상 | 결과 | 최고 상태 | 빔 | 메모 |", "|---|---|---|---:|---|"]
        for r in bad:
            out.append(f"| {r['video']} | {r['outcome']} | {r.get('max_state')} | {r.get('t_beam') or '-'} | "
                       f"{r.get('note', '')} |")
    out.append("")

    # ------------------------------------------------------------------ 모듈별 시간
    out += ["## 2. 모듈별 처리 시간 (프레임 단위, ms)", "", STAT_HEAD]
    rows = [("wait_ms", "카메라 대기", "찍힌 뒤 비전이 집어 들기까지 (앞 프레임 처리 중이면 길어짐)"),
            ("decode_ms", "디코딩", "VideoCapture.read (밀린 프레임 grab 포함)"),
            ("resize_ms", "리사이즈", "resize_width"),
            ("pre_ms", "전처리", "letterbox + blob"),
            ("infer_ms", "추론", "onnxruntime session.run"),
            ("post_ms", "후처리", "NMS·좌표 복원"),
            ("track_ms", "추적", "IouTracker"),
            ("pet_ms", "반려동물", "every_n 프레임마다 (모델 없으면 0)"),
            ("msg_ms", "메시지", "PoseFrame + JSON 직렬화"),
            ("vision_ms", "비전 합계", "디코딩~메시지"),
            ("ipc_ms", "전달 + 루프 대기", "비전 프로세스 → 큐 → 안전 루프가 꺼낼 때까지 (루프 주기 --loop-ms 포함)"),
            ("queue_ms", "정렬", "꺼낸 뒤 같은 바퀴의 다른 입력과 시간순 정렬 → 해석 시작"),
            ("analysis_ms", "해석", "PoseAnalyzer + 상태 머신"),
            ("cap_to_decision_ms", "프레임 지연", "찍힌 순간 → 해석 끝 (frame age)")]
    for k, label, note in rows:
        out.append(stat_row(label, [num(f.get(k)) for f in frames], 2 if k in ("track_ms", "msg_ms", "ipc_ms",
                                                                                   "queue_ms", "analysis_ms") else 1,
                            note))
    out.append("")
    if results:
        proc = sum(num(r.get("frames_processed")) or 0 for r in results)
        drop = sum(num(r.get("frames_dropped")) or 0 for r in results)
        vfps = stats([num(r.get("video_fps")) for r in results])
        if proc and vfps:
            out.append(f"- 처리 프레임: 영상 프레임 중 {proc / (proc + drop) * 100:.0f}% 처리 ({drop:.0f} 프레임 버림) "
                       f"→ 실효 약 {vfps['mean'] * proc / (proc + drop):.1f} fps (영상 평균 {vfps['mean']:.0f} fps)")
    if inputs:
        out += ["", "장치 입력 (빔·문·카) → 해석 반영:", "", STAT_HEAD]
        for src in sorted({i["src"] for i in inputs}):
            xs = [num(i.get("poll_ms")) for i in inputs if i["src"] == src]
            out.append(stat_row(f"{src} 입력 대기", xs, 2, "입력 시각 → 루프가 해석에 넣은 시각"))
        out.append(stat_row("장치 입력 해석", [num(i.get("analysis_ms")) for i in inputs], 3, "상태 머신"))
    out.append("")

    # ------------------------------------------------------------------ end-to-end
    out += ["## 3. End-to-end 시간", "", "### 위험(DANGER_MOVING) 경로", "", STAT_HEAD]
    tps = [r for r in results if r.get("danger") == "1"]
    chain = [("danger_decision_ms", "① 입력 → 결정", "결정을 완성한 입력(마지막 프레임이 찍힌 순간 또는 빔 끊김) → 상태 결정", 1),
             ("st_tx_ms", "② 결정 → st 송신", "상태 결정 → 시리얼에 danger 쓰기 완료", 2),
             ("esp_stop_rtt_ms", "③ st 송신 → 정지 보고", "ESP32 수신·모터 0·car stopped 보고가 Pi 에 도착 (왕복)", 1),
             ("e2e_stop_ms", "①+②+③ 입력 → 정지 확인", "end-to-end (Pi 가 정지 보고를 받은 시각 기준)", 1),
             ("rescue_start_ms", "st 송신 → rescue start", "", 1),
             ("door_open_s", "st 송신 → 출발층 문 열림 (s)", "정지·대기 0.5 s·복귀·문 열림", 2),
             ("rescue_s", "st 송신 → rescue done (s)", "", 2),
             ("cloud_enqueue_ms", "클라우드 큐 넣기", "안전 루프가 막히는 시간", 3),
             ("cloud_ack_ms", "클라우드 전송 (PUBACK)", "큐 → AWS IoT Core 수신 확인", 1),
             ("cloud_e2e_ms", "입력 → 클라우드 수신", "end-to-end (클라우드)", 1),
             ("clip_ready_s", "클립 완료 (s)", "danger → 뒤 post_s 녹화 + 인코딩 + 업로드", 2),
             ("clip_encode_s", "클립 인코딩 (s)", "ffmpeg", 2),
             ("clip_upload_s", "클립 업로드 (s)", "S3", 2)]
    for k, label, note, d in chain:
        xs = [num(r.get(k)) for r in tps]
        if any(x is not None for x in xs):
            out.append(stat_row(label, xs, d, note))
    causes = {}
    for r in tps:
        causes[r.get("danger_cause", "?")] = causes.get(r.get("danger_cause", "?"), 0) + 1
    if causes:
        out += ["", "결정을 완성한 입력: " + ", ".join(f"{k} {v}회" for k, v in causes.items())
                + " (frame = 빔이 먼저 끊기고 비전이 나중에 확인, beam = 비전 경고가 먼저 있고 빔이 나중)"]
    rescue = [r.get("rescue_result") for r in tps if r.get("rescue_result")]
    if rescue:
        out.append(f"- 출발층 복귀: done {rescue.count('done')} · failed {rescue.count('failed')}"
                   + ("" if not any(r.get("esp_fault") for r in tps) else
                      f" · 고장 {', '.join(sorted({r['esp_fault'] for r in tps if r.get('esp_fault')}))}"))
    out += ["", "### 감속(SLOW_OBSERVE) 경로", "", STAT_HEAD,
            stat_row("빔 끊김 → SLOW 결정", [num(r.get("slow_decision_ms")) for r in results if r.get("slow") == "1"],
                     2, "st=warning 송신은 같은 루프에서")]
    out += ["", "### 참고", "",
            "- 모든 시각은 Pi 의 monotonic 시계. ESP32 쪽 시각은 Pi 가 줄을 받은 순간이므로 ③ 은 시리얼 왕복이 포함된 값이다.",
            "- ③ 은 fake(같은 프로세스)·sim(가상 시리얼)에서는 1 ms 안팎이다. 실제 USB 시리얼·ESP32 루프 값은 --esp32 /dev/ttyUSB0 로 잰다.",
            "- 감지 시간은 처리 지연이 아니라 '빔이 끊긴 뒤 영상 속 사람이 끌려가는 게 보이기까지' 를 포함한다.",
            "- 프레임이 버려지면(처리 fps < 영상 fps) 비전이 드문드문 보게 되어 정확도·감지 시간이 PC 결과와 달라질 수 있다."]
    return "\n".join(x for x in out if x is not None) + "\n"


ARCH_NAME = {"mono": "① 예전 구조", "sched": "② + OS 스케줄링", "split": "③ + 태스크 분리"}


def compare(arch_dirs: Dict[str, List[str]]) -> str:
    """같은 영상을 --arch 별로 돌린 결과를 한 표로. arch_dirs = {"mono": [폴더...], "sched": [...], ...}"""
    data = {}
    for arch, dirs in arch_dirs.items():
        res, fr, inp, run = [], [], [], {}
        for d in dirs:
            res += [r for r in read_csv(os.path.join(d, "results.csv")) if not r.get("error")]
            fr += read_csv(os.path.join(d, "frames.csv"))
            inp += read_csv(os.path.join(d, "inputs.csv"))
            p = os.path.join(d, "run.json")
            if os.path.exists(p):
                run = json.load(open(p, encoding="utf-8"))
        data[arch] = (res, fr, inp, run)
    archs = list(arch_dirs)

    def cell(xs, d=1):
        s = stats([x for x in xs if x is not None])
        return "-" if not s else f"{fmt(s['p50'], d)} / {fmt(s['p95'], d)} / {fmt(s['max'], d)}"

    def row(label, get, d=1, note=""):
        return f"| {label} | " + " | ".join(cell(get(*data[a]), d) for a in archs) + f" | {note} |"

    head = "| 항목 (ms, p50 / p95 / 최대) | " + " | ".join(ARCH_NAME.get(a, a) for a in archs) + " | 설명 |"
    sep = "|---|" + "---:|" * len(archs) + "---|"
    out = ["# 태스크 분리·스케줄링 비교", ""]
    for a in archs:
        run = data[a][3]
        sch = run.get("sched", {})
        out.append(f"- **{ARCH_NAME.get(a, a)}** (`--arch {a}`): " + (", ".join(f"{k} {v}" for k, v in sch.items())
                                                                    if sch else "-"))
    r0 = next((data[a][3] for a in archs if data[a][3]), {})
    out += [f"- 장비 {r0.get('host')} ({r0.get('machine')}) · esp32={r0.get('esp32')} · beam={r0.get('beam')} · "
            f"영상 {len(r0.get('videos', []))}편 × {r0.get('repeat', 1)}회", ""]

    out += ["## 안전 경로 (빔·ESP32 → 결정 → 송신)", "", head, sep,
            row("빔 끊김 → st=warning 송신", lambda r, f, i, m: [num(x.get("beam_to_st_ms")) for x in r], 2,
                "빔 입력 → 감속 결정 → 시리얼 쓰기"),
            row("장치 입력 → 해석 반영", lambda r, f, i, m: [num(x.get("poll_ms")) for x in i], 2,
                "빔·문·카 입력 시각 → 상태 머신에 들어간 시각 (루프가 깨는 데 걸린 시간)"),
            row("ESP32 입력 → 해석 반영", lambda r, f, i, m: [num(x.get("poll_ms")) for x in i if x.get("src") == "esp32"],
                2, "시리얼 줄 수신 → 상태 머신"),
            row("② 결정 → st 송신", lambda r, f, i, m: [num(x.get("st_tx_ms")) for x in r], 2, "DANGER 결정 → 시리얼 쓰기"),
            row("③ st 송신 → 정지 보고", lambda r, f, i, m: [num(x.get("esp_stop_rtt_ms")) for x in r], 1, "ESP32 왕복"),
            "", "## 비전 경로 (프레임 → 결정)", "", head, sep,
            row("추론", lambda r, f, i, m: [num(x.get("infer_ms")) for x in f], 1, "onnxruntime"),
            row("비전 합계", lambda r, f, i, m: [num(x.get("vision_ms")) for x in f], 1, "디코딩~메시지"),
            row("비전 → 자세 프로세스", lambda r, f, i, m: [num(x.get("hop_ms")) for x in f], 2, "③ 만"),
            row("자세 해석", lambda r, f, i, m: [num(x.get("pose_ms")) if x.get("pose_ms") else
                                               num(x.get("analysis_ms")) for x in f], 2,
                "①② 는 안전 루프 안, ③ 은 별도 프로세스"),
            row("안전 루프 점유 (프레임 1개)", lambda r, f, i, m: [num(x.get("analysis_ms")) for x in f], 2,
                "프레임 하나 처리하느라 안전 루프가 막힌 시간"),
            row("전달 + 대기", lambda r, f, i, m: [num(x.get("ipc_ms")) for x in f], 2, "→ 안전 루프가 꺼낼 때까지"),
            row("프레임 지연 (찍힘 → 결정)", lambda r, f, i, m: [num(x.get("cap_to_decision_ms")) for x in f], 1, ""),
            row("① 입력 → DANGER 결정", lambda r, f, i, m: [num(x.get("danger_decision_ms")) for x in r], 1, ""),
            row("①+②+③ 입력 → 정지 확인", lambda r, f, i, m: [num(x.get("e2e_stop_ms")) for x in r], 1, "end-to-end"),
            "", "## 처리량·정확도", "",
            "| 항목 | " + " | ".join(ARCH_NAME.get(a, a) for a in archs) + " |", "|---|" + "---:|" * len(archs)]

    def thr(res):
        proc = sum(num(r.get("frames_processed")) or 0 for r in res)
        drop = sum(num(r.get("frames_dropped")) or 0 for r in res)
        v = stats([num(r.get("video_fps")) for r in res])
        return f"{v['mean'] * proc / (proc + drop):.1f} fps ({drop:.0f} 버림)" if proc and v else "-"

    def acc(res):
        c = {k: sum(1 for r in res if r.get("outcome") == k) for k in ("TP", "FN", "FP", "TN")}
        return f"TP {c['TP']} · FN {c['FN']} · FP {c['FP']} · TN {c['TN']}"
    out.append("| 실효 처리 fps | " + " | ".join(thr(data[a][0]) for a in archs) + " |")
    out.append("| 정확도 | " + " | ".join(acc(data[a][0]) for a in archs) + " |")
    out += ["", "- ①·② 는 안전 루프가 --loop-ms(10 ms) 주기로 폴링하고, ③ 은 입력이 오면 바로 깬다.",
            "- SCHED_FIFO 가 'FIFO:Operation not permitted' 이면 코어 고정·nice 만 적용된 결과다 (e2e/README.md '스케줄링 권한').",
            "- 정확도가 달라지면 처리 fps(버린 프레임) 차이 때문인지 먼저 본다."]
    return "\n".join(out) + "\n"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="e2e 결과 정리")
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    text = report(a.dirs)
    print(text)
    if a.out:
        with open(a.out, "w", encoding="utf-8") as f:
            f.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
