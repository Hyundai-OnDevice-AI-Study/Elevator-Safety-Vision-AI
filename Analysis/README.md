# Analysis — 해석·조건판별 팀

끈 끼임은 **IR 브레이크빔**(카 도어-승강장 도어 사이 틈, 위·아래 2개)이 직접 감지한다.
자세는 비전이 보낸 **PoseFrame** 으로 '외력에 의한 흐트러짐'만 판단한다(0 NORMAL / 2 CAUTION / 3 DANGER).
상태 머신이 빔·자세·문·카 상태를 합쳐 **안전 상태**를 정해 제어 명령(`ActionCommand`)을 낸다.
모델·영상 없이, 비전이 녹화한 jsonl 만으로 개발·채점할 수 있다.

출력은 사람마다 `level`(안정화된 수준)과 `raw_level`(그 프레임 규칙만으로 낸 순간 수준) 두 가지.
안정화는 수준별 최소 지속·유지 시간(`rules.json` 의 `stab_min_on_s`, `stab_hold_s`)으로 깜빡임을 없앤다.
'문이 열릴 때까지 DANGER 유지'(래치)는 상태 머신 몫이다.

```
door_analysis/
  pose_features.py     자세 흐트러짐 규칙 (PoseAnalyzer)
  smoothing.py         One Euro 필터 (키포인트 떨림 제거, 관절별 신뢰도 게이트·끊김 후 초기화)
  stabilizer.py        수준 안정화 (최소 지속·유지 시간)
  scoring.py           채점 기준 (evaluate·stress·테스트 공용)
  state.py             안전 상태 머신 (6상태, 래치, 출발 보류, 명령)
  pipeline.py          PoseAnalyzer + 상태 머신 묶음 (메시지 넣으면 내보낼 메시지가 나옴)
config/
  rules.json           임계값 (pose · pet · beam · state · vision_timeout_s). 코드에 숫자 넣지 않기
  scenarios/labels.json  채점용 영상 목록 (경로는 Analysis/ 기준)
data/poses/            비전이 녹화한 PoseFrame jsonl
tools/evaluate.py      시나리오 채점 (통과율, 미탐, 오탐, 단계별 첫 시각, 감지 지연)
tools/stress.py        노이즈 × FPS × 시드 조합 채점 (Pi 에서 FPS 가 떨어지면 어떻게 되는지)
tools/run_state.py     녹화 PoseFrame + 문·카 이벤트 재생 → 상태 변화·명령 출력
tests/test_analysis.py Sim 17종 + cam03 실영상 회귀 + 규칙별 단위 테스트
```

## 실행 (Analysis/ 폴더에서)

```bash
python -m pytest -q
python tools/evaluate.py --sim                                          # 가짜 시나리오 17종 채점
python tools/stress.py                                                  # fps 15/8/5 × 노이즈 3단계 × 시드 5개 (약 20초)
python tools/run_state.py --label cam03_leash_drag                      # 상태 머신 재생 (문·카 이벤트는 labels.json)
python tools/run_state.py --label cam03_leash_drag --reset-at 9.0       # 관리자 리셋까지
python tools/evaluate.py --labels config/scenarios/labels.json --timeline   # 실영상 채점, 프레임별 수준
```

문틈 좌표는 카메라 설치 정보라 비전 설정(`../Vision/config/vision*.json`)에 있다. `labels.json` 의 `vision_config` 가 그 파일을 가리킨다.

## 임계값 조정 순서

1. 비전 `--show` 로 키포인트가 문틈 근처에서 제대로 나오는지 눈으로 확인
2. `evaluate.py --timeline` 로 프레임별 수준 확인 → 실패한 시나리오의 `debug` 값(wrist_d, hip_v_to_door, lean …)을 보고 `rules.json` 수정
3. 수정 후 **모든** 시나리오를 다시 채점 (하나 고치면 다른 게 깨지는지 확인)

## 자세 규칙 (외력에 의한 흐트러짐)

| 수준 | 근거 (`reasons`) | 내용 |
|---|---|---|
| 3 | `dragged_toward_door` | 걷지 않는데, 몸이 기운 상태(또는 방금 버팀)로 엉덩이가 문쪽으로 `drag_speed` 이상 이동 |
| 3 | `collapse_after_brace` | 최근 1초 안에 버팀이 있었고, 엉덩이가 발보다 문쪽으로 갑자기 쏠림 |
| 2 | `bracing_against_door` | 상체를 문 반대쪽으로 `lean_away` 이상 기울인 채 `brace_s` 유지 |

- **걷기**: 문 방향 발목 간격이 +/- 로 바뀌는 횟수가 초당 1번(`gait_rate_max`)을 넘으면 걷는 중. 발이 안 보이면 걷지 않는 것으로 본다
- **기울어짐**이 외력의 근거다. 똑바로 선 채 몸 전체가 움직이는 것(걸어서 다가감, 카메라 흔들림)은 흐트러짐으로 보지 않는다
- 기울기는 절대값이 아니라 **그 사람의 평소 기울기에서 벗어난 정도**로 본다. 비스듬한 광각 CCTV 에서는 똑바로 선 사람도
  0.25 정도 기울어 보인다(cam03 실측). 평소 기울기는 `lean_base_tau_s` 로 천천히 따라가고, 크게 기운 프레임은 반영하지 않는다
- `leaning_on_door`(등을 문에 기댐)는 수준과 별개 플래그로 내보낸다

## 가짜 시나리오 (`common/door_common/fake_pose.py`)

- 저장소 9종 + v0.4 합성 8종(`v04_*`). 시나리오마다 문 설정이 달라 `door_config(name)` 으로 받는다
- 손만 움직이는 시나리오(`point_gap`, `slide`, `v04_S7_slide`)는 끈 감지가 빔 몫이므로 자세 수준을 기대하지 않는다

## 안전 상태 머신 (`state.py`)

범위: 줄·끈이 문에 낀 채로 **카가 움직이는 상황**만 다룬다 (정지 상태의 출발 보류·문 재개방은 하지 않는다).

| 상태 | 들어가는 조건 | Pi 쪽 경보 (상태가 바뀔 때 한 번) | ESP32 로 보내는 st | 빠져나감 |
|---|---|---|---|---|
| DOOR_OPEN | 문 open | 부저·경광등 off | normal | 문 closing/closed |
| MONITORING | 문 닫힘, 근거 없음 | 부저·경광등 off | normal | 근거 생기면 |
| WARNING | 자세 흐트러짐(수준 3) · 문에 기댐 · 반려동물 문 앞 | 경광등 노랑, 부저 짧게, 음성 | normal | 근거 사라지고 1.5초 |
| SLOW_OBSERVE | **이동 중** 빔만 끊김, 비전 정상 (의심) | 부저 연속, 빨강, 음성, 비상 전송 | **warning** (ESP32 감속) | 비전 근거가 나오면 DANGER_MOVING, 카가 서면 끝 |
| DANGER_MOVING | **이동 중** 빔 끊김 + 비전 근거(`state.confirm_by`) (확정) | 부저 연속, 빨강, 음성, 비상 전송 | **danger** (ESP32 비상정지 → 출발층 복귀 → 문 열림) | **관리자 리셋까지 유지** (`state.danger_moving_reset`) |
| FAULT | PoseFrame 이 `vision_timeout_s` 동안 없음 / status 오류 지속 / 장치 고장 이벤트 | 경광등 노랑 점멸, 음성, 고장 알림 | normal (ESP32 동작은 클라우드 연동 때 정함) | 원인 해소 |

우선순위 DANGER_MOVING > SLOW_OBSERVE > FAULT > WARNING > MONITORING. `PoseAnalyzer` 결과는 순간 근거이고, 래치는 상태 머신이 맡는다.
ESP32 로는 명령 대신 `sm.esp32_state`(normal / warning / danger) 하나만 보낸다 (`Control/PROTOCOL.md`).
관리자 리셋(`DeviceEvent operator reset`)으로 DANGER_MOVING 이 풀리면 st 가 danger 에서 바뀌고, ESP32 는 이것을 비상정지 해제(emergency_reset)로 처리한다.
ESP32 의 복귀 실패(`rescue: failed`)는 고장 알림(`notify fault`)을 낸다.

**빔 판단** (`rules.json` 의 `beam`): 빔은 1개. 문이 `closed` 가 되고 `settle_s` 가 지난 뒤부터 본다. 그때 빔이 끊겨 있거나
그 뒤 한 번이라도 끊기면 끼임으로 **래치**한다. 끈·줄은 빔을 지나가면 다시 `unbroken` 이 되지만 이미 끼어 지나간 것이므로,
래치는 `unbroken`·카 정지·문 열림으로 풀리지 않고 **관리자 리셋(`operator reset`) 때만** 같이 초기화된다.
문이 열려 있을 때의 끊김(사람이 지나감)은 무시한다.
빔 이벤트는 `DeviceEvent(kind="beam", value="broken" | "unbroken")` 이고, Pi 의 빔 센서 프로세스
(`Control/pi/door_control/beam_sensor.py`)가 UDP 로 보낸다. 디바운스는 센싱 쪽에서 한다.
(예전 `top_blocked`/`bottom_clear` 등도 같은 빔 하나로 받는다.)

이벤트·명령 이름은 `common/door_common/messages.py` 의 `DeviceEvent`·`ActionCommand` 주석에 정리했다.
상태 머신의 `ActionCommand` 는 Pi 쪽 경보(`buzzer`·`beacon`·`voice`·`notify`)뿐이고, 상태가 바뀔 때 한 번만 나간다.
