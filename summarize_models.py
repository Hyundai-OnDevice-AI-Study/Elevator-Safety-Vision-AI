"""[PC] 모델 비교표 만들기.

  프로젝트 루트에서:  python summarize_models.py
  읽는 파일: out/cmp/<모델>.csv (check_videos 결과), out/cmp/pi/<모델>.csv · temps.csv (Pi 속도, 있으면)
  출력: 화면 표 + out/cmp/summary.csv
"""
import csv
import glob
import os

CMP = os.path.join("out", "cmp")
PI = os.path.join(CMP, "pi")
MODELS = os.path.join("Vision", "models")


def read(p):
    with open(p, encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def is_entrap(v):
    return "entrap" in v or v.startswith("cam03")


acc = {}
for p in sorted(glob.glob(os.path.join(CMP, "*.csv"))):
    name = os.path.splitext(os.path.basename(p))[0]
    if name == "summary":
        continue
    acc[name] = {r["video"]: r for r in read(p)}

# 모든 모델이 감지한 끼임 영상만으로 첫 위험 시각 평균 (영상 구성이 같아야 공정)
ent_all = [set(v for v, r in rows.items() if is_entrap(v) and r["first_danger_s"]) for rows in acc.values()]
common = set.intersection(*ent_all) if ent_all else set()

temps = {}
if os.path.exists(os.path.join(PI, "temps.csv")):
    temps = {r["model"]: r for r in read(os.path.join(PI, "temps.csv"))}

out = []
for name, rows in acc.items():
    ent = [r for v, r in rows.items() if is_entrap(v)]
    nor = [r for v, r in rows.items() if v.startswith("normal_")]
    mean = lambda xs: round(sum(xs) / len(xs), 2) if xs else None
    row = {
        "model": name,
        "size_MB": round(os.path.getsize(os.path.join(MODELS, name + ".onnx")) / 1e6, 2)
        if os.path.exists(os.path.join(MODELS, name + ".onnx")) else None,
        "entrap_detect": f"{sum(int(r['max_level']) >= 3 for r in ent)}/{len(ent)}",
        "missed": " ".join(r["video"] for r in ent if int(r["max_level"]) < 3) or "-",
        "normal_fp_closed": f"{sum(int(r['max_level']) >= 3 for r in nor)}/{len(nor)}",
        "fp_videos": " ".join(r["video"].replace("normal_", "") for r in nor if int(r["max_level"]) >= 3) or "-",
        "det%_entrap": mean([float(r["det_pct"]) for r in ent]),
        "det%_normal": mean([float(r["det_pct"]) for r in nor]),
        "kconf": mean([float(r["kconf"]) for r in ent + nor]),
        "first_danger_common_s": mean([float(rows[v]["first_danger_s"]) for v in common]),
        "pc_infer_ms": mean([float(r["infer_ms"]) for r in ent + nor]),
    }
    pi = os.path.join(PI, name + ".csv")
    if os.path.exists(pi):
        tot = [r for r in read(pi) if r["video"] == "_전체"][0]
        row.update({"pi_infer_ms": float(tot["infer"]), "pi_total_ms": float(tot["total"]),
                    "pi_p95_ms": float(tot["p95"]), "pi_fps": float(tot["fps"])})
        if name in temps:
            row.update({"pi_end_temp": temps[name]["end_temp"], "throttled": temps[name]["throttled"]})
    out.append(row)

keys = []
for r in out:
    keys += [k for k in r if k not in keys]
with open(os.path.join(CMP, "summary.csv"), "w", newline="", encoding="utf-8-sig") as f:
    w = csv.DictWriter(f, fieldnames=keys)
    w.writeheader()
    w.writerows(out)

show = ["model", "size_MB", "entrap_detect", "normal_fp_closed", "det%_entrap", "det%_normal", "kconf",
        "first_danger_common_s", "pc_infer_ms", "pi_infer_ms", "pi_total_ms", "pi_fps", "pi_end_temp"]
print(f"첫 위험 평균은 모든 모델이 감지한 끼임 {len(common)}개 기준\n")
print(" | ".join(show))
for r in out:
    print(" | ".join(str(r.get(k, "-")) for k in show))
print("\n놓친 끼임 / 정상 오탐 영상")
for r in out:
    print(f"  {r['model']:32s} 놓침: {r['missed']:40s} 오탐: {r['fp_videos']}")
print("\n저장:", os.path.join(CMP, "summary.csv"))
