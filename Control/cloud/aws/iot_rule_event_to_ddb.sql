-- 규칙 이름: elevator_event_to_ddb   (SQL 버전 2016-03-23)
-- 작업: DynamoDBv2 → elevator_events  (역할 elevator_iot_dynamo_role)
SELECT
  *,
  timestamp() AS timestamp,
  topic(2) AS device_id,
  floor(timestamp() / 1000) + 7776000 AS expire_at
FROM 'elevator/+/event'
