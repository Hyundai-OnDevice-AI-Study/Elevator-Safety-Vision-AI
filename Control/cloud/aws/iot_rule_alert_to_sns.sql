-- 규칙 이름: elevator_alert_to_sns   (SQL 버전 2016-03-23)
-- 작업: SNS → elevator_alerts, 메시지 형식 RAW  (역할 elevator_iot_sns_role)
SELECT
  *,
  parse_time('yyyy-MM-dd HH:mm:ss', event_ts, 'Asia/Seoul') AS time_kst,
  topic(2) AS device_id
FROM 'elevator/+/event'
WHERE event = 'danger' OR event = 'fault'
