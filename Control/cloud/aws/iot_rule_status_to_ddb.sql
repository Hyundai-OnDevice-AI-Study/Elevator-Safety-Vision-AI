-- 규칙 이름: elevator_status_to_ddb   (SQL 버전 2016-03-23)
-- 작업: DynamoDBv2 → elevator_status  (역할 elevator_iot_status_role)
-- 기기당 한 줄 (device_id + kind='status') 을 최신 값으로 덮어쓴다.
SELECT
  *,
  topic(2) AS device_id,
  'status' AS kind,
  timestamp() AS updated_at
FROM 'elevator/+/status'
