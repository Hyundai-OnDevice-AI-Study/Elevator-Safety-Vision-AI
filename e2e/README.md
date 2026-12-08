# e2e — 전체 파이프라인 통합 시험

> 한 번에 돌리려면 저장소 루트의 **`python run_eval.py`** (점검 → 단위 테스트 → 이 도구 → `EVAL.md`). 아래는 세부 설명.

영상(가상 카메라) → 비전 → 해석 → ESP32(st) → 클라우드까지 한 번에 돌리며 **정확도**, **모듈별 시간**, **end-to-end 시간**을 잰다.
실제 시스템과 같은 코드(`door_vision`, `door_analysis`, `door_control`)를 그대로 부르고, 그 사이사이에서 시각만 기록한다.

```
 영상 파일 ──(실시간, 늦으면 프레임 버림)──▶ [비전 프로세스] 디코딩·전처리·추론·후처리·추적
                                                   │ PoseFrame + 단계별 시간
                                                   ▼
 빔 (시나리오 / beam_sensor.py UDP) ──────▶ [안전 루프 10 ms] AnalysisPipeline ──st──▶ ESP32 (실제·시뮬레이터·가짜)
 문·카 (ESP32 / 시나리오) ────────────────▶        │                                   │ car stopped · rescue · door
                                                   └──StateChange──▶ CloudLink(AWS IoT) · ClipRecorder(S3)
```

## 빠르게

```bash
# 저장소 루트에서
python e2e/run_e2e.py --esp32 none --beam-noise                 # 모든 영상: 해석 정확도 + 비전·해석 시간 (하드웨어 없이)
python e2e/run_e2e.py --esp32 sim  --beam-noise --cloud dry     # + 실제 펌웨어(new_elev)를 PC 에서 돌려 제어 루프까지
python -m pytest -q e2e                                         # 도구 자체 시험
```

결과는 `out/e2e/<시각>_<모드>/report.md` (표), `results.csv`(영상별), `frames.csv`(프레임별 시간), `inputs.csv`(장치 입력),
`events.csv`(시간순 기록). 여러 번 돌린 결과는 `python e2e/e2e_report.py out/e2e/*_hw --out report.md` 로 합친다.

## Pi + 실제 키트에서

1. **준비**: ESP32(new_elev 펌웨어)를 USB 로 연결, 브레이크빔(GPIO26, `Control/pi/door_control/beam_sensor.py` 기준),
   AWS 인증서 (`Control/cloud/README.md`). 카를 1층 마커 위에 둔다.
2. **실행**

   ```bash
   source ~/venvs/iot/bin/activate
   export AWS_IOT_ENDPOINT=xxxx-ats.iot.ap-northeast-2.amazonaws.com CLIP_BUCKET=elevator-clips-<계정ID> \
          AWS_IOT_CRED_ENDPOINT=xxxx.credentials.iot.ap-northeast-2.amazonaws.com
   python e2e/run_e2e.py --esp32 /dev/ttyUSB0 --floor 1 --cloud aws --clip s3 \
          Vision/videos/leash Vision/videos/lift Vision/videos/scarf
   ```

   - `--floor 1` : 시작할 때 `{"cmd":"set_floor","fl":1}` + `{"cmd":"reset"}` (부팅 직후 `position_unknown` 고장 해제)
   - 영상마다 먼저 `● 지금 1층 → 목표 3층: select 버튼을 2번` 이 나온다 (키트 꼭대기 층은 `--top-floor`, 기본 3). select 를 눌러 목표층을 맞추면(ESP32 의 `# target 3` 로 확인)
     영상이 시작되고, `▶ 출발(execute) 버튼 3… 2… 1… 지금!` 에 맞춰 출발 버튼만 누른다.
     (펌웨어는 목표층 == 현재층이면 출발 대신 문을 열고, 리셋 `{"cmd":"reset"}` 은 목표층을 현재층으로 되돌린다.)
     시각 차이는 `depart_offset_s` 로 기록되고, 시나리오 빔은 **실제 출발 시각 기준**으로 맞춰 들어간다.
     시험 중 ESP32 의 `#` 줄(`depart 1 -> 5`, `departure blocked: no_pi` 등)이 화면에 같이 나온다.
   - 사람 대신 Pi 가 누르게 하려면 `--depart gpio:<select BCM>,<execute BCM>` (Pi 3.3 V 출력 → 키트 GPIO35·34, GND 공통 배선).
   - 실제 빔으로 하려면 `--beam gpio:26` (이 도구가 `beam_sensor.py` 를 띄워 UDP 로 받는다 = 실제 시스템과 같은 경로.
     극성이 반대면 `--beam-invert`). 빔은 상태 머신이 **관리자 리셋까지 래치**하므로, 줄을 끼운 채 다음 영상으로 가면 바로 래치된다.
     따로 띄운 센서를 받기만 하려면 `--beam udp:5601`.
   - danger 가 나면 키트가 정지·출발층 복귀·문 열림까지 한다. 끝나면 도구가 관리자 리셋(st=normal + `{"cmd":"reset"}`)을 보내고,
     카가 서고 문이 닫히면 다음 영상으로 간다.
3. **정상 영상 오탐 시험**: `--beam-noise` 를 붙여 `Vision/videos/normal` 을 돌린다 (아래 '정확도').

## 장치 모드

| `--esp32` | 문·카 | st 에 대한 반응 | ③ 정지 왕복 시간 | 용도 |
|---|---|---|---|---|
| `none` | 시나리오 (`video_events.json`) | 없음 | - | 해석 정확도, 비전·해석 시간 (run_video 와 같은 조건) |
| `fake` | 가짜 ESP32 (`fake_esp32.py`) | 파이썬 흉내 | ≈0 (같은 프로세스) | 빠른 제어 루프 확인 |
| `sim[:펌웨어.ino]` | **실제 펌웨어 코드**를 PC/Pi 에서 실행 (`fw_sim/`) | 펌웨어 그대로 | 가상 시리얼(pty) 왕복 | 하드웨어 없이 펌웨어·프로토콜 확인 |
| `/dev/ttyUSB0` | 실제 키트 | 실제 | **USB 시리얼 + ESP32 루프** | 최종 측정 |

`sim` 은 `Control/ElevatorCar/new_elev_refactored/original/new_elev__1.ino` 를 `fw_sim/build.sh` 로 빌드해
(ArduinoJson 은 처음 한 번 GitHub 에서 받음) 가상 시리얼에 붙인다. 층 센서는 모터 PWM 으로 카 위치를 적분해 흉내 낸다
(PWM 600 에서 한 층 `--fake-floor-s` 초, 기본 2 s. 실제 키트에서 재서 맞추면 좋다). 버튼은 파이프로 누른다.

**출발 전 문 상태는 영상(시나리오) 기준이다.** 키트의 문은 영상 속 문과 따로 움직이므로, 출발 전에는 시나리오의 문 이벤트를,
출발 뒤에는 ESP32 가 보고한 문·카를 해석에 넣는다 (문이 열려 있으면 자세 판정을 하지 않는 규칙이 영상과 맞게 동작하도록).

## 정확도

| 영상 | 정답 | 맞음 / 틀림 |
|---|---|---|
| 끼임 (`*entrap*`, `cam03_leash_drag`) | DANGER_MOVING 이 나와야 함 | TP / FN |
| 정상 (`normal_*`) | DANGER_MOVING 이 나오면 안 됨 | TN / FP |

- 끼임 영상의 빔은 `video_events.json` 의 시각에 `broken` → (지속시간 뒤) `unbroken` 으로 넣는다. 끊김은 관리자 리셋까지 래치된다. DANGER 는 빔 + 비전이 둘 다 있어야 나오므로
  **끼임 영상의 정확도 = 빔이 끊긴 뒤 비전이 확인하는가** 이다.
- 정상 영상은 그대로 두면 빔이 없어 DANGER 가 날 수 없다. `--beam-noise` 를 주면 '문이 1 초 이상 닫힌 첫 구간'에서 0.3 s 뒤 출발,
  다시 0.3 s 뒤 빔이 한 번 끊긴다 (빔 노이즈·옷자락 스침). 그 뒤 카가 멈추거나 문이 열리는 장면에서 시험을 끝낸다.
  이 동안 비전이 경고를 내면 SLOW_OBSERVE → DANGER_MOVING 이 되어 **오탐(FP)** 이다. 닫힌 구간이 없는 영상은 평가에서 뺀다(NA).
- 빔 노이즈 없이 돌린 정상 영상은 `vision_warn_s`(비전 단독 WARNING 시간, Pi 경보만)로 비전 오경보 정도를 본다.
- `--esp32 none` 에서는 영상에 도착 장면이 없으면 출발 `--trip-s`(기본 1→3층 = 2개 층 × `--fake-floor-s` 2 s = 4 s) 뒤 카가 선다고 본다.
  SLOW_OBSERVE 는 카가 움직이는 동안 계속 관찰하므로, 이동 시간이 길수록 오탐 기회도 늘어난다.
- **감지 시간**(`detect_delay_s`) = 빔 끊김 → DANGER 결정. 처리 지연이 아니라 영상 속 사람이 끌려가는 게 보이기까지를 포함한다.
  실제 키트에서는 이동이 이보다 먼저 끝나면(도착) danger 가 안 나서 FN 이 된다 (`note` 에 `arrived_at_…` 로 남음).

## 시간

**모듈별 (프레임마다, `frames.csv`)**

| 칸 | 재는 것 |
|---|---|
| `wait_ms` | 프레임이 찍힌 뒤 비전이 집어 들기까지 (앞 프레임 처리 중이면 길어짐) |
| `decode_ms` · `resize_ms` | `VideoCapture.read` (밀린 프레임 `grab` 포함) · `resize_width` |
| `pre_ms` · `infer_ms` · `post_ms` | `PoseEstimator.last_timing` (letterbox+blob · `session.run` · NMS) |
| `track_ms` · `pet_ms` · `msg_ms` | `IouTracker` · 반려동물 모델(`every_n`, 모델 없으면 0) · PoseFrame + JSON |
| `ipc_ms` | 비전 프로세스 → 큐 → 안전 루프가 꺼낼 때까지 (`--loop-ms` 주기 포함) |
| `analysis_ms` | `AnalysisPipeline.handle` (자세 해석 + 상태 머신) |
| `cap_to_decision_ms` | **프레임이 찍힌 순간 → 해석 끝** (프레임 나이) |

**End-to-end (위험 경로, `results.csv`)**

```
 결정을 완성한 입력 ──①──▶ DANGER 결정 ──②──▶ st=danger 시리얼 쓰기 ──③──▶ ESP32 'car stopped' 수신
 (마지막 프레임이 찍힌 순간 or 빔 끊김)                                          └─ rescue start · 출발층 문 열림 · rescue done
                       └──────────────▶ CloudLink 큐 ──▶ AWS PUBACK (cloud_ack_ms, cloud_e2e_ms)
```

| 칸 | 뜻 |
|---|---|
| `danger_decision_ms` ① | 입력 → 결정. 비전이 마지막에 확인했으면 그 프레임이 **찍힌** 순간부터 (비전 처리 시간 포함) |
| `st_tx_ms` ② | 결정 → `{"hb":n,"st":"danger"}` 쓰기 |
| `esp_stop_rtt_ms` ③ | 쓰기 → `car stopped` 수신 (시리얼 왕복 + ESP32 처리. 모터 0 은 그 사이 어딘가) |
| `e2e_stop_ms` | ①+②+③ |
| `rescue_start_ms` · `door_open_s` · `rescue_s` | 쓰기 → 복귀 시작 · 출발층 문 열림 · 복귀 완료 |
| `cloud_enqueue_ms` · `cloud_ack_ms` · `cloud_e2e_ms` | 안전 루프가 막힌 시간 · 큐 → PUBACK · 입력 → PUBACK (`--cloud aws`) |
| `clip_ready_s` · `clip_encode_s` · `clip_upload_s` | danger → 클립 업로드 끝 (뒤 `post_s` 녹화 포함) · ffmpeg · S3 |

모든 시각은 Pi 의 monotonic 시계다. ESP32 쪽 시각은 Pi 가 줄을 받은 순간이다.

## 데모 영상 (`--show`)

실행 중에는 자세 결과·상태·이벤트를 메모리에 모으기만 하고(프레임당 리스트에 추가 한 번), 모든 시험이 끝난 뒤
결과 폴더 `demo/` 에 오버레이 영상과 자막을 만든다. 실행 중에 영상을 다시 디코딩하거나 화면에 그리지 않으므로
비전 처리 fps 와 안전 경로에 영향이 없다.

```bash
python run_eval.py --hw /dev/ttyUSB0 --floor 1 --beam gpio:26 --show --no-noise --depart gpio:20,21 \
    Vision/videos/normal/<정상>.mp4 Vision/videos/leash/<위험>.mp4
python e2e/e2e_show.py out/eval/<결과 폴더>          # 다시 만들기 (--width 로 크기)
```

- `demo/<영상>.mp4`: CCTV 영상 + 뼈대(그 프레임의 자세 결과, 자세 수준 색) + 상태 띠(NORMAL / WARNING / SLOW DOWN /
  DANGER) + 키트 상태(층·방향·문·카·빔·ESP32 st) + 최근 이벤트. 영상 시작 1초 전부터 실제 시간과 같은 길이라
  키트를 찍은 영상과 시각을 맞추기 쉽다. 상태는 그 시각에 시스템이 실제로 가졌던 값(실제 ESP32·빔 센서)이다.
- `demo/<영상>.srt`: 상태 전이 한글 자막 (출발, 빔 끊김 → 감속, 끼임 확인 → 긴급 정지, 출발층 복귀, 문 열림, 관리자 리셋).
- `demo/<영상>.json`: 기록 원본. `--repeat` 이면 `__2`, `__3` 이 붙는다.

## 태스크 구조 (`--arch`, 기본 `split`)

기본은 `split` + 비전 4코어(`--vision-cpus all`)다. `mono`·`sched` 는 예전 구조와 비교할 때만 쓴다.
같은 영상을 세 가지 구조로 돌려 지연을 비교할 수 있다. `python run_eval.py --compare-arch --quick` 이면 셋을 차례로 돌려
`out/eval/<시각>_compare/COMPARE.md` 한 장으로 낸다 (구조별 상세는 `mono/`, `sched/`, `split/` 의 report.md).

| `--arch` | 태스크 구조 | 스케줄링 | 안전 루프가 깨는 방식 |
|---|---|---|---|
| `mono` (예전) | 비전 프로세스 + 안전 루프 하나 (자세 해석·상태 머신·ESP32·빔·클라우드 큐) | 없음 (onnxruntime 4스레드가 4코어 모두 사용) | 10 ms 폴링 |
| `sched` | 같음 | 안전 루프·ESP32 수신·빔 센서 = 코어 0 + SCHED_FIFO 50/49/48, 비전 = 코어 1~3 (onnxruntime 3스레드), 클라우드·클립 = nice +10 | 10 ms 폴링 |
| `split` (기본) | 자세 해석을 **별도 프로세스**(SCHED_FIFO 40, `--pose-fifo`)로 떼어 안전 루프는 상태 머신·입출력만 | `sched` 와 같음 | **입력이 오면 바로** (ESP32·빔·자세 결과가 깨움, 최대 10 ms) |

비교 항목: 빔 끊김 → st 송신, 장치 입력 → 해석 반영, 안전 루프 점유(프레임 1개), 프레임 지연, 입력 → 정지 확인,
실효 fps, 정확도. 모두 p50 / p95 / 최대.

### 스케줄링 권한

SCHED_FIFO 는 root 이거나 rtprio 한도가 있어야 한다. 없으면 코어 고정·nice 만 적용되고 `스케줄링:` 줄에
`FIFO:Operation not permitted` 가 찍힌다 (결과는 그대로 나오지만 ② ③ 의 효과가 줄어든다).
권한 없이 돌릴 때는 `--vision-cpus rest` 가 낫다 (비전이 안전 루프 코어를 같이 쓰지 않게). 한 번만 설정:

```bash
echo "$USER - rtprio 80" | sudo tee /etc/security/limits.d/90-rtprio.conf    # 다시 로그인한 뒤
ulimit -r                                                                     # 80 이 나오면 됨
```

또는 `sudo -E .venv/bin/python run_eval.py --compare-arch ...` (AWS 인증서 경로 등 환경 변수가 그대로 넘어가는지 확인).

- 시뮬레이터(`sim`)는 ESP32 흉내를 같은 Pi 에서 돌리므로 CPU 를 조금 나눠 쓴다. 최종 값은 실제 키트(`--hw`)로.
- `--compare-arch` 를 sim·fake 로 돌리면 한 층 이동을 3 s 로 둔다 (이동이 짧으면 DANGER 전에 도착해 위험 경로를 못 잼).

## 주의

- 가상 카메라는 영상 fps 로 프레임을 낸다. Pi 가 느리면 프레임을 버리므로(실제 카메라와 같음) **PC 결과와 정확도가 다를 수 있다**.
  `frames_dropped` 와 '처리 fps' 를 같이 본다. 모델 비교는 `--model Vision/models/yolo11n-pose_256_int8_static.onnx`.
- `video_events.json` 의 문·카·빔 시각은 영상을 보고 맞춘 가정값이다. 시각을 고치면 결과가 달라진다.
- AWS 를 쓰지 않으면 `--cloud dry` 로 보낼 이벤트만 기록한다 (전송 시간은 없음).
