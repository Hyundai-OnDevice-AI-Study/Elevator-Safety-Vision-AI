#!/usr/bin/env bash
# [Pi] 모델 12개 end-to-end 속도 측정 (끼임 17개, 영상마다 앞 MAX 프레임)
#   cd ~/Elevator-Safety-Vision-AI/Vision && source <venv>/bin/activate && bash bench_models_pi.sh
#   모델마다 CPU 가 COOL℃ 아래로 식을 때까지 기다린 뒤 시작한다 (앞 모델의 열이 뒤 모델에 불리하지 않게).
#   결과: ~/bench/<모델>.csv, 온도·스로틀링 기록: ~/bench/temps.csv
MAX=${MAX:-60}        # 영상마다 측정할 프레임 수 (m 모델이 느려서 줄임. 17개 x 60 = 1020 프레임)
COOL=${COOL:-50}      # 시작 온도 상한 (℃)
SIZE=320
OUT=~/bench
mkdir -p "$OUT"
[ -f "$OUT/temps.csv" ] || echo "model,start_temp,end_temp,throttled" > "$OUT/temps.csv"
temp() { vcgencmd measure_temp | grep -o '[0-9.]*'; }

for m in yolo11n-pose yolo11s-pose yolo11m-pose yolo26n-pose yolo26s-pose yolo26m-pose; do
  for q in "" "_int8_static"; do
    name=${m}_${SIZE}${q}
    f=models/$name.onnx
    [ -f "$f" ] || { echo "없음: $f (건너뜀)"; continue; }
    [ -f "$OUT/$name.csv" ] && { echo "이미 있음: $name (건너뜀)"; continue; }
    while [ "$(temp | cut -d. -f1)" -ge "$COOL" ]; do echo "  식히는 중 $(temp)℃"; sleep 30; done
    t0=$(temp)
    echo "=== $name  (시작 ${t0}℃)"
    python tools/e2e_bench.py --models "$f" --videos videos/leash videos/lift videos/scarf \
        --threads 4 --max-frames "$MAX" --out "$OUT/$name.csv" | tail -3
    echo "$name,$t0,$(temp),$(vcgencmd get_throttled | cut -d= -f2)" >> "$OUT/temps.csv"
  done
done
echo "끝. $OUT 폴더를 PC 의 out/cmp/pi 로 복사하세요."
