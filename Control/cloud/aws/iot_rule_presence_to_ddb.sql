-- 규칙 이름: elevator_presence_to_ddb   (SQL 버전 2016-03-23)
-- 작업: DynamoDBv2 → elevator_status  (역할 elevator_iot_status_role)
-- IoT Core 가 자동으로 내는 연결/끊김 이벤트. Pi 전원이 나가도 keep-alive(30초) 끊김 뒤 disconnected 가 온다.
SELECT
  clientId AS device_id,
  'presence' AS kind,
  eventType AS presence,
  timestamp AS presence_ts
FROM '$aws/events/presence/+/+'
WHERE startswith(clientId, 'elevator_')
