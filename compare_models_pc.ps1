# [PC] YOLO11 / YOLO26 n·s·m 변환(onnxslim) + INT8 양자화 + 정확도(check_videos) 일괄 실행
#   프로젝트 루트(Elevator-Safety-Vision-AI)에서:  powershell -ExecutionPolicy Bypass -File compare_models_pc.ps1
#   이미 만든 모델 파일은 건너뛴다. 정확도 결과는 out/cmp/<모델>.csv 와 .txt
$ErrorActionPreference = "Continue"
$models = "yolo11n-pose", "yolo11s-pose", "yolo11m-pose", "yolo26n-pose", "yolo26s-pose", "yolo26m-pose"
$size = 320
$videos = "Vision/videos/leash", "Vision/videos/scarf", "Vision/videos/lift", "Vision/videos/normal"
New-Item -ItemType Directory -Force out/cmp | Out-Null

# 1) 변환 + 양자화 (Vision 폴더에서)
Push-Location Vision
foreach ($m in $models) {
    $fp = "models/${m}_${size}.onnx"
    $q8 = "models/${m}_${size}_int8_static.onnx"
    $extra = @()
    if ($m -like "yolo26*") { $extra = @("--nms-free") }          # YOLO26: NMS 없는 출력 (1, 300, 57)
    if (-not (Test-Path $fp)) {
        Write-Host "=== 변환: $m" -ForegroundColor Cyan
        python tools/export_onnx.py --model "$m.pt" --imgsz $size @extra   # onnxslim 정리는 기본으로 켜짐
    }
    if (-not (Test-Path $q8)) {
        Write-Host "=== INT8 양자화: $m" -ForegroundColor Cyan
        python tools/quantize_int8.py $fp --calib videos --mode static
    }
}
Pop-Location

# 2) 정확도: 끼임 17 + 정상 20 을 모델마다 한 번에
foreach ($m in $models) {
    foreach ($q in "", "_int8_static") {
        $name = "${m}_${size}${q}"
        $f = "Vision/models/$name.onnx"
        if (-not (Test-Path $f)) { Write-Host "없음: $f (건너뜀)" -ForegroundColor Yellow; continue }
        if (Test-Path "out/cmp/$name.csv") { Write-Host "이미 있음: out/cmp/$name.csv (건너뜀)"; continue }
        Write-Host "=== 정확도: $name" -ForegroundColor Cyan
        python check_videos.py @videos --model $f --csv "out/cmp/$name.csv" | Tee-Object -FilePath "out/cmp/$name.txt"
    }
}
Write-Host "`n끝. out/cmp 폴더를 확인하세요." -ForegroundColor Green
