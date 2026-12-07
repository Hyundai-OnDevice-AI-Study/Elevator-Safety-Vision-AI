# Cloud — 위험 이벤트 모니터링 (AWS, 서울 ap-northeast-2)

클라우드의 역할은 두 가지다.

1. **위험 이벤트 알림·이력** — 단계(normal/warning/danger/fault)가 바뀔 때만 이벤트를 보내 DynamoDB 에 쌓고 Grafana 로 본다. danger·fault 는 이메일(SNS)로 알린다.
2. **판단 근거 클립** — danger 일 때만 앞 10초·뒤 5초 영상을 S3 에 올린다. 이벤트에는 그 위치(`clip_key`)가 들어가고, Grafana 에서 클릭하면 재생된다.

판단은 전부 Pi 가 한다. 클라우드는 저장·알림·표시만 한다.

```
Pi (Control/pi)
 ├─ cloud_link.py ──MQTT/TLS──▶ IoT Core  elevator/<thing>/event
 │                                ├─ Rule elevator_event_to_ddb ─▶ DynamoDB elevator_events ─▶ Grafana Cloud
 │                                └─ Rule elevator_alert_to_sns ─▶ Lambda elevator_alert_notify ─▶ SNS elevator_alerts ─▶ 이메일 (danger·fault)
 └─ clip_recorder.py ──(IoT 인증서 → 임시 키)──▶ S3 elevator-clips-<계정ID>/clips/<thing>/…mp4
                                                     ▲
                       Grafana clip_key 클릭 ─▶ Lambda elevator_clip_link ─▶ 5분 임시 링크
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

## AWS 리소스

| 서비스 | 이름 | 설정 | 파일 |
|---|---|---|---|
| IoT Core Thing | `elevator_pi_01` | 인증서 자동 생성 (저장소 밖 `~/.aws-iot/elevator_pi_01/`) | |
| IoT 정책 | `elevator_pi_policy` | 자기 client ID·토픽만, 역할 별칭 사용 | `aws/iot_policy_elevator_pi.json` |
| IoT Rule | `elevator_event_to_ddb` | 전부 DynamoDB 로 | `aws/iot_rule_event_to_ddb.sql` |
| IoT Rule | `elevator_alert_to_sns` | danger·fault 만 Lambda `elevator_alert_notify` 로 | `aws/iot_rule_alert_to_sns.sql` |
| DynamoDB | `elevator_events` | PK `device_id`(문자열), SK `timestamp`(**숫자**), provisioned 5/5 · auto scaling 끔, TTL `expire_at` | |
| SNS | `elevator_alerts` | 표준, 이메일 구독 | |
| S3 | `elevator-clips-<계정ID>` | 퍼블릭 차단, 수명 주기 `clips/` 90일 만료 | |
| IAM 역할 | `elevator_clip_upload_role` | 신뢰: IoT 자격 증명 공급자, 권한: 자기 폴더 PutObject | `aws/iam_clip_upload_trust.json`, `aws/iam_clip_upload_policy.json` |
| IoT 역할 별칭 | `elevator_clip_upload_alias` | → `elevator_clip_upload_role`, 3600초 | |
| Lambda | `elevator_alert_notify` | Python 3.12, 이메일 제목·본문 만들어 SNS 발행. 환경 변수 `TOPIC_ARN`·`CLIP_LINK_URL`·`CLIP_TOKEN` | `lambda/elevator_alert_notify/lambda_function.py`, `aws/iam_lambda_alert_notify_policy.json` |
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
원인   : 위쪽 빔 끊김 + 비전 확인
조치   : 비상정지 후 출발층 복귀

판단 근거 클립 (앞 10초 · 뒤 5초):
https://<clip_link 함수URL>/?key=clips/elevator_pi_01/2026/12/04/<event_id>.mp4&token=<TOKEN>
```

SNS 이메일 제목은 ASCII 로만 쓴다 (한글이면 오류 문구로 바뀔 수 있음). 클립 링크는 열 때마다 새 임시 링크를 만들므로 메일을 나중에 열어도 90일 동안 동작한다.
`CLIP_TOKEN` 은 `elevator_clip_link` 의 `TOKEN` 과 같은 값이다. 토큰을 바꾸면 두 Lambda 와 Grafana 데이터 링크를 같이 바꾼다.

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
