# Cloud — 위험 이벤트 모니터링 (AWS, 서울 ap-northeast-2)

클라우드의 역할은 두 가지다.

1. **위험 이벤트 알림·이력** — 단계(normal/warning/danger/fault)가 바뀔 때만 이벤트를 보내 DynamoDB 에 쌓는다. danger·fault 는 이메일(SNS)로 알린다.
2. **판단 근거 클립** — danger 일 때만 앞 10초·뒤 5초 영상과 그 순간 사진을 S3 에 올린다. 이벤트에는 그 위치(`clip_key`)가 들어간다.

보는 곳은 **관제 대시보드**(Lambda `elevator_dashboard`, 엘리베이터 목록·현재 상태·클립·로그)와 Grafana(이력 분석)다.

판단은 전부 Pi 가 한다. 클라우드는 저장·알림·표시만 한다.

```
Pi (Control/pi)
 ├─ cloud_link.py ──MQTT/TLS──▶ IoT Core  elevator/<thing>/event
 │                                ├─ Rule elevator_event_to_ddb ─▶ DynamoDB elevator_events ─▶ Grafana Cloud
 │                                └─ Rule elevator_alert_to_sns ─▶ Lambda elevator_alert_notify ─▶ SNS elevator_alerts ─▶ 이메일 (danger·fault)
 │               ──MQTT/TLS──▶ IoT Core  elevator/<thing>/status   (바뀔 때만)
 │                                └─ Rule elevator_status_to_ddb ─▶ DynamoDB elevator_status (기기당 최신 한 줄)
 │                 IoT Core 연결/끊김 ─▶ Rule elevator_presence_to_ddb ─▶ DynamoDB elevator_status
 └─ clip_recorder.py ──(IoT 인증서 → 임시 키)──▶ S3 elevator-clips-<계정ID>/clips/<thing>/…mp4 · …jpg

브라우저 ─▶ Lambda elevator_dashboard (함수 URL) ─▶ elevator_status · elevator_events 읽기 + 클립 임시 링크
메일·Grafana 의 클립 링크 ─▶ Lambda elevator_clip_link ─▶ 5분 임시 링크
```

## 이벤트 형식 (`elevator/<thing>/event`, v1)

```json
{
  "event_id": "elevator_pi_01-1796300012000",
  "event_ts": 1796300012000,
  "event": "danger",
  "prev": "warning",
  "state": "DANGER_MOVING",
  "trigger": "beam,vision",
  "car": { "moving": true, "floor": 1 },
  "beam": { "broken": true },
  "vision": { "pose_level": 3 },
  "action": "emergency_stop_return",
  "clip_key": "clips/elevator_pi_01/2026/12/04/elevator_pi_01-1796300012000.mp4",
  "v": 1
}
```

| event | 상태 머신 상태 | 알림 | 클립 |
|---|---|---|---|
| `normal` | DOOR_OPEN, MONITORING, WARNING (비전 단독 경고는 오탐이 많아 Pi 에서만 경보) | | |
| `warning` | SLOW_OBSERVE (이동 중 빔 끊김) | | |
| `danger` | DANGER_MOVING (빔 + 비전 → 비상정지·출발층 복귀) | 이메일 | ✅ |
| `fault` | FAULT | 이메일 | |

- 단계가 바뀔 때만 보낸다 (normal → normal 은 보내지 않음). danger 에서 벗어나는 이벤트는 `trigger: emergency_reset`.
- `device_id`·`timestamp`(AWS 수신 ms)·`expire_at`(+90일)은 IoT Rule 이 붙인다.

## 상태 형식 (`elevator/<thing>/status`, v1)

대시보드의 현재 층·운행·센서 칸에 쓰인다. 값이 바뀔 때만 보낸다 (주기 전송 없음).

```json
{
  "level": "danger", "state": "DANGER_MOVING",
  "floor": 2, "dir": "down", "door": "closed", "car": "moving",
  "beam": { "broken": false, "latched": true },
  "esp32": true, "rescue": "start", "reset_lock": true,
  "status_ts": 1796623000000, "v": 1
}
```

- `dir`: 프로토콜에 방향이 없어서 이동 중 층이 바뀌는 쪽으로 정한다 (`up`/`down`, 첫 층을 지나기 전 `moving`, 정지 `stop`).
- `esp32`: Pi↔ESP32 하트비트 (`Esp32Link.link_up`). `rescue`: 마지막 출발층 복귀 보고 (`none`/`start`/`done`/`failed`).
- Pi 온라인 여부는 Pi 가 보내지 않는다. IoT Core 의 연결/끊김 이벤트를 `elevator_presence_to_ddb` 가 같은 테이블에 `kind=presence` 로 넣는다.

## AWS 리소스

| 서비스 | 이름 | 설정 | 파일 |
|---|---|---|---|
| IoT Core Thing | `elevator_pi_01` | 인증서 자동 생성 (저장소 밖 `~/.aws-iot/elevator_pi_01/`) | |
| IoT 정책 | `elevator_pi_policy` | 자기 client ID·토픽만, 역할 별칭 사용 | `aws/iot_policy_elevator_pi.json` |
| IoT Rule | `elevator_event_to_ddb` | 전부 DynamoDB 로 | `aws/iot_rule_event_to_ddb.sql` |
| IoT Rule | `elevator_alert_to_sns` | danger·fault 만 Lambda `elevator_alert_notify` 로 | `aws/iot_rule_alert_to_sns.sql` |
| DynamoDB | `elevator_events` | PK `device_id`(문자열), SK `timestamp`(**숫자**), provisioned 5/5 · auto scaling 끔, TTL `expire_at` | |
| IoT Rule | `elevator_status_to_ddb` | 상태 → DynamoDB (덮어쓰기) | `aws/iot_rule_status_to_ddb.sql` |
| IoT Rule | `elevator_presence_to_ddb` | IoT 연결/끊김 → DynamoDB | `aws/iot_rule_presence_to_ddb.sql` |
| IAM 역할 | `elevator_iot_status_role` | 위 두 규칙용, `elevator_status` PutItem | `aws/iam_iot_status_rule_policy.json` |
| DynamoDB | `elevator_status` | PK `device_id`(문자열), SK `kind`(문자열: `status`/`presence`), provisioned 5/5 · auto scaling 끔 | |
| SNS | `elevator_alerts` | 표준, 이메일 구독 | |
| S3 | `elevator-clips-<계정ID>` | 퍼블릭 차단, 수명 주기 `clips/` 90일 만료 | |
| IAM 역할 | `elevator_clip_upload_role` | 신뢰: IoT 자격 증명 공급자, 권한: 자기 폴더 PutObject | `aws/iam_clip_upload_trust.json`, `aws/iam_clip_upload_policy.json` |
| IoT 역할 별칭 | `elevator_clip_upload_alias` | → `elevator_clip_upload_role`, 3600초 | |
| Lambda | `elevator_alert_notify` | Python 3.12, 이메일 제목·본문 만들어 SNS 발행. 환경 변수 `TOPIC_ARN`·`CLIP_LINK_URL`·`CLIP_TOKEN` | `lambda/elevator_alert_notify/lambda_function.py`, `aws/iam_lambda_alert_notify_policy.json` |
| Lambda | `elevator_dashboard` | Python 3.12, 메모리 256 MB, 제한 시간 10초, 함수 URL(인증 NONE + 토큰). 파일 2개(`lambda_function.py`, `index.html`). 환경 변수 `TOKEN`·`BUCKET` | `lambda/elevator_dashboard/`, `aws/iam_lambda_dashboard_policy.json` |
| Lambda | `elevator_clip_link` | Python 3.12, 함수 URL(인증 NONE + 토큰), 환경 변수 `BUCKET`·`TOKEN` | `lambda/elevator_clip_link/lambda_function.py`, `aws/iam_lambda_clip_read_policy.json` |
| Grafana Cloud | DynamoDB 데이터소스 | Default Region `ap-northeast-2` | |

`<ACCOUNT_ID>`, `<CLIP_BUCKET>` 은 콘솔에 붙여 넣을 때 실제 값으로 바꾼다 (저장소에는 넣지 않는다).

## Pi 설정

```bash
sudo apt install -y ffmpeg
python3 -m venv ~/venvs/iot && source ~/venvs/iot/bin/activate
pip install -r Control/pi/requirements.txt
```

| 환경 변수 | 값 | 쓰는 곳 |
|---|---|---|
| `AWS_IOT_ENDPOINT` | `xxxx-ats.iot.ap-northeast-2.amazonaws.com` (IoT Core → 설정) | cloud_link |
| `AWS_IOT_THING` | `elevator_pi_01` | 둘 다 |
| `AWS_IOT_CERT_DIR` | `~/.aws-iot/elevator_pi_01` (기본값) | 둘 다 |
| `AWS_IOT_CRED_ENDPOINT` | `aws iot describe-endpoint --endpoint-type iot:CredentialProvider` 결과 | clip_recorder |
| `CLIP_BUCKET` | `elevator-clips-<계정ID>` | clip_recorder |

Pi 시계는 NTP 로 맞춘다 (`event_ts` 가 Pi 벽시계).

시험:

```bash
cd Control/pi
python -m pytest -q
python -m door_control.cloud_link --dry-run                 # 무엇을 보내는지
python -m door_control.cloud_link --ride                    # 대시보드 시험: 운행 한 번 (상태 + 이벤트)
python -m door_control.cloud_link                           # 가짜 상태 변화 8개 → 5개 전송
python -m door_control.clip_recorder --video ../../Vision/videos/leash/cam03_leash_drag.mp4 --at 6 --dry-run
python -m door_control.clip_recorder --video ../../Vision/videos/leash/cam03_leash_drag.mp4 --at 6   # S3 업로드
```

## 알림 메일

```
제목: [DANGER] elevator_pi_01 F1 emergency stop

[DANGER] 위험 — 끼임 끌림 의심

기기   : elevator_pi_01
층     : 1층
시각   : 2026-12-04 09:49:39 (KST)
원인   : 빔 끊김 + 비전 확인
조치   : 비상정지 후 출발층 복귀

판단 근거 클립 (앞 10초 · 뒤 5초):
https://<clip_link 함수URL>/?key=clips/elevator_pi_01/2026/12/04/<event_id>.mp4&token=<TOKEN>
```

SNS 이메일 제목은 ASCII 로만 쓴다 (한글이면 오류 문구로 바뀔 수 있음). 클립 링크는 열 때마다 새 임시 링크를 만들므로 메일을 나중에 열어도 90일 동안 동작한다.
`CLIP_TOKEN` 은 `elevator_clip_link` 의 `TOKEN` 과 같은 값이다. 토큰을 바꾸면 Lambda 들(`elevator_clip_link`·`elevator_alert_notify`, 같은 값을 쓴다면 `elevator_dashboard`)과 Grafana 데이터 링크를 같이 바꾼다.

## 관제 대시보드 (elevator_dashboard)

함수 URL 을 브라우저로 열면 된다. 처음 한 번 토큰을 묻고 그 브라우저에 저장한다. `?demo=1` 을 붙이면 가짜 데이터로 화면만 본다.

- 좌측: 엘리베이터 목록 (최근 이벤트 순, 온라인 점, 단계, 층·운행). 기본은 **가장 최근 이벤트가 난 기기를 자동으로** 보여준다. 다른 기기를 누르면 그 기기로 고정되고, `최근 발생 자동` 을 누르면 다시 따라간다.
- 우측: 현재 층 · 위험 상태 · 운행 상태 / 판단 근거 클립 (가장 최근 danger, 로그의 ▶ 보기로 다른 클립) / 장치 및 센서 상태 / 안전 제어 프로세스 / 이벤트 로그 (CSV 다운로드).
- 갱신: 목록·상태 3초, 로그 10초 (새 이벤트가 오면 바로). 같은 응답을 Lambda 가 2초 동안 재사용해서 여러 명이 열어도 DynamoDB 읽기가 크게 늘지 않는다.
- 클립이 아직 업로드 전이면 사진(있으면)과 "준비 중"을 보여주고 15초 뒤 다시 불러온다.

## Grafana 대시보드

쿼리 (세 패널 공통): `SELECT * FROM "elevator_events" WHERE "device_id" = 'elevator_pi_01'`
변환 첫 줄 (공통): `Convert field type → timestamp → Time`. 시간 범위 Last 24 hours, 새로고침 30s.

| 패널 | 타입 | 설정 |
|---|---|---|
| 현재 상태 | Stat | Filter fields `timestamp`, `event` · Calculation `Last *` |
| 단계 이력 | State timeline | Filter fields `timestamp`, `event` |
| 이벤트 로그 | Table | Organize fields `timestamp`, `event`, `prev`, `trigger`, `state`, `action`, `clip_key` · Sort by timestamp (Reverse) · `clip_key` 데이터 링크 `https://<함수URL>/?key=${__value.raw}&token=<TOKEN>` |

Value mappings: normal 초록 · warning 노랑 · danger 빨강 · fault 보라.

대시보드 JSON 을 저장소에 올릴 때는 데이터 링크의 `token` 을 지우고 올린다.

## 주의

- 인증서·개인키·Lambda 토큰은 저장소에 올리지 않는다 (`.gitignore`).
- 리전은 전부 서울. 새로 만든 S3 버킷은 전역 주소가 한동안 us-east-1 로 가므로 Lambda 는 리전 주소로 고정해 두었다.
- 비용: 이 규모(이벤트 수백 건, 클립 수십 개)에서는 월 1달러 미만. AWS Budgets 월 $5 알림 설정.
