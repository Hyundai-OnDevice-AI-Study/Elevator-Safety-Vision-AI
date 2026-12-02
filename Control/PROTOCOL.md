# ESP32 ↔ Raspberry Pi 시리얼 프로토콜 (초안 v0.2, PROTO_VERSION 2)

> 상태: **제안안**. `[합의 필요]` 표시는 제어 팀과 정해야 하는 값/동작이다.
> 수치는 처음 돌려 보기 위한 제안값이며, 미니어처에서 재 보고 고친다.
> 이 문서를 바꾸면 `PROTO_VERSION` 을 올리고, Pi 쪽 `Control/pi/door_control/esp32_link.py` 도 같이 고친다.

## 0. 역할 경계 (가장 먼저 합의할 것)

- **운행은 ESP32 가 결정한다.** 층 선택·출발·도착·문 자동 개폐는 지금처럼 ESP32 가 버튼으로 한다.
- **Pi 는 판단 결과(상태)만 보낸다.** `normal` / `warning` / `danger` 세 가지. 어떻게 움직일지는 ESP32 가 정한다 (3장).
- **ESP32 는 상태를 보고한다.** 문 `open/closing/closed`, 카 `stopped/moving`, 고장, 출발층 복귀.
- 다루는 상황은 **끼인 채로 카가 움직이는 경우뿐**이다. 카가 서 있을 때의 끼임(출발 보류 등)은 범위 밖.
- 판단은 Analysis 상태 머신(`Analysis/door_analysis/state.py`)이 한다.
  단, **Pi 와 연결이 끊겼을 때의 안전 동작(5장)은 ESP32 가 스스로** 한다.

```
Analysis 상태 머신 ──esp32_state (normal|warning|danger)──▶ Pi 브리지 ──{"hb":n,"st":..}──▶ ESP32
                  ◀──DeviceEvent(kind=door/car/fault/rescue)── Pi 브리지 ◀──JSON 한 줄── ESP32
```

| 상태 머신 | ESP32 로 보내는 `st` |
|---|---|
| `DANGER_MOVING` (빔 끊김 + 비전 경고 이상, 이동 중) | `danger` |
| `SLOW_OBSERVE` (빔 끊김 + 비전 정상, 이동 중) | `warning` |
| 그 밖 (`DOOR_OPEN`, `MONITORING`, `WARNING`, `FAULT`) | `normal` |

`WARNING`(비전만 경고)은 Pi 쪽 경보만 울리고 카는 건드리지 않는다. `FAULT` 를 ESP32 에 어떻게 알릴지는 클라우드 연동 때 다시 정한다.

빔·부저·경광등·음성은 Pi 에 직접 붙어 있으므로 이 프로토콜에 없다.

## 1. 물리 계층 · 프레이밍

| 항목 | 값 |
|---|---|
| 연결 | USB 시리얼 (ESP32 `Serial`) |
| 속도 | 115200 bps, 8N1 |
| 한 메시지 | **JSON 객체 한 줄 + `\n`** (최대 128 바이트) |
| 인코딩 | ASCII (한글 쓰지 않음) |
| 디버그 출력 | 반드시 **`#` 로 시작**하는 줄. Pi 는 `#` 줄과 JSON 이 아닌 줄을 무시(로그만)한다 |

지금 펌웨어의 `Serial.println("Moving Up")` 같은 출력은 `Serial.println("# Moving Up")` 처럼 바꾼다.
필드 이름은 `common/door_common/messages.py` 의 `DeviceEvent`·`ActionCommand` 와 같게 쓴다.
`ts`·`type`·`v` 는 ESP32 가 보내지 않는다. **시각은 Pi 가 받은 순간 `time.monotonic()` 으로 붙인다** (ESP32 `millis()` 는 쓰지 않음).

## 2. ESP32 → Pi

| 줄 | 언제 | Pi 에서 바뀌는 것 |
|---|---|---|
| `{"hello":1,"fw":"car-0.5","proto":2}` | 부팅 직후 1번 | 로그. 이어서 현재 상태를 `door`/`car` 줄로 보낸다 |
| `{"hb":34,"fl":2}` | **200 ms 마다** | 연결 확인 + 현재 층 (`fl`) |
| `{"kind":"door","value":"open"}` | 문이 다 열렸을 때 (**바뀌는 즉시**) | `DeviceEvent("door","open")` |
| `{"kind":"door","value":"closing"}` | 닫기 시작할 때 | `DeviceEvent("door","closing")` |
| `{"kind":"door","value":"closed"}` | 다 닫혔을 때 | `DeviceEvent("door","closed")` |
| `{"kind":"car","value":"moving"}` | 모터 출발 | `DeviceEvent("car","moving")` |
| `{"kind":"car","value":"stopped"}` | 모터 정지 (도착·비상정지·타임아웃 모두) | `DeviceEvent("car","stopped")` |
| `{"kind":"fault","value":"motor_timeout"}` | 고장 감지 (`stop_with_error()` 자리) | `DeviceEvent("fault","motor_timeout")` |
| `{"kind":"rescue","value":"start"}` / `"done"` / `"failed"` | 출발층 복귀 시작 / 도착해서 문 엶 / 실패 | `DeviceEvent("rescue", …)`. failed 면 Pi 가 고장 알림 |

- 하트비트에는 `hb`, `fl` 만 싣는다. 문·카 상태는 **바뀔 때 따로 즉시** 보낸다.
- 문·카 줄은 부팅 때, 그리고 **Pi 하트비트가 끊겼다 다시 들어올 때** 현재 값을 한 번 더 보낸다 (그 사이 잃은 변화를 맞추기 위함).
- 고장 문자열은 짧은 영문 snake_case: `motor_timeout`, `door_timeout`, `floor_sensor`, `rescue_timeout` … `[합의 필요]` 목록
- ack 는 없다 (Pi 가 seq 를 붙이지 않음).

## 3. Pi → ESP32

| 줄 | 언제 |
|---|---|
| `{"hb":77,"st":"normal"}` | **200 ms 마다**, 그리고 `st` 가 바뀌는 순간 즉시 한 번 더 |

`st` 는 `normal` / `warning` / `danger` 중 하나다. 같은 값이 계속 오므로 줄 하나를 잃어도 다음 하트비트에서 맞춰진다.

| `st` | 카가 움직이는 중 | 카가 서 있음 |
|---|---|---|
| `danger` | **즉시** 모터 0 → `car stopped` 보고 → `es=1` 래치 → `rescue start` → **출발층으로 복귀** → 문 열기 → `rescue done`. 래치 동안 문을 열어 두고 모든 출발 거부 | 아무것도 안 함 (범위 밖) |
| `warning` | 이번 이동을 `SLOW_SPEED` 로 계속. 도착하면 평소 속도로 | 아무것도 안 함 |
| `normal` | 평소대로 | 평소대로 |

- **`danger` → 다른 값으로 바뀌면 = `emergency_reset`.** ESP32 는 래치(`es`)를 풀고 평소 동작(문 자동 닫힘 포함)으로 돌아간다. 저절로 출발하지는 않는다.
  Pi 쪽에서 이 전환은 **관리자 리셋**(`DeviceEvent("operator","reset")`)으로만 일어난다. 상태 머신은 `DANGER_MOVING` 을 래치한다.
- 복귀 중에 `danger` 가 다시 와도 처음부터 다시 하지 않는다 (래치 중엔 무시).

## 4. ESP32 가 지켜야 할 시간

| 항목 | 요구 | 비고 |
|---|---|---|
| `st` 수신 → 반응 | **≤ 50 ms** | 이동 중·문 동작 중에도. 그래서 `delay()` 로 기다리는 루프 금지 (6장) |
| `st=danger` 수신 → 모터 0 | **≤ 20 ms** `[합의 필요]` | 받은 루프에서 바로 |
| 상태 바뀜 → 보고 | ≤ 50 ms | |
| 하트비트 간격 | 200 ms | |

## 5. 연결이 끊겼을 때 (ESP32 단독 안전 동작)

Pi 하트비트가 **600 ms** 동안 안 오면 ESP32 는 "Pi 없음" 상태로 간다.

| 그때 카가 | ESP32 동작 |
|---|---|
| 서 있음 | 출발 금지 (내부 플래그). 문 자동 개폐는 그대로 |
| 움직이는 중 | **이번 이동은 목표 층까지 끝내고** 그 뒤 출발 금지 `[합의 필요]` (대안: 즉시 정지) |

- 하트비트가 다시 오면 "Pi 없음" 해제, 현재 `door`/`car` 를 다시 보낸다.
- 비상정지 래치(`es`)는 연결이 끊겨도 **유지**한다. 해제는 `st` 가 `danger` 에서 바뀔 때만.
- Pi 쪽도 ESP32 하트비트가 600 ms 동안 없으면 `DeviceEvent("fault","esp32_link")` 를 상태 머신에 넣는다 → `FAULT`.
  다시 들어오면 `DeviceEvent("fault","clear")`. (주의: 지금 상태 머신의 `clear` 는 모든 장치 고장을 지운다.)

## 6. 테스트 도구 (`Control/pi/`)

```bash
cd Control/pi
python -m pytest -q                                          # 프로토콜·가짜 ESP32 테스트
python -m door_control.esp32_bridge --fake                   # 하드웨어 없이: 가짜 ESP32 와 대화
python -m door_control.esp32_bridge --port /dev/ttyUSB0      # 실제 ESP32 와 대화
```

브리지 창에서 손으로 넣는다:
```
normal | warning | danger                            → ESP32 로 보낼 st
go 3                                                  → (가짜 ESP32 만) 3층 버튼
quiet                                                 → 하트비트 송신 멈춤/재개 (끊김 시험)
```
받은 줄과 만들어진 `DeviceEvent` 가 시각과 함께 찍힌다.

Pi 메인 프로그램에서는 이렇게 붙인다:
```python
bridge = Esp32Bridge(port="/dev/ttyUSB0")
sm = SafetyStateMachine(rules, door="closed", car="stopped", start_ts=now())
while True:
    for ev in bridge.poll():                 # DeviceEvent (문·카·고장·복귀·연결)
        route(sm.handle(ev))
    route(sm.tick(now()))
    bridge.set_state(sm.esp32_state)         # 바뀔 때만 즉시 전송, 하트비트에도 실림
    ...
def route(outs):
    for m in outs:
        ...                                  # buzzer/beacon/voice/notify 는 Pi 에서 바로
```
