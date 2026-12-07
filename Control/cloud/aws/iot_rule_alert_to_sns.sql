-- 규칙 이름: elevator_alert_to_sns   (SQL 버전 2016-03-23)
-- 작업: Lambda → elevator_alert_notify (읽기 쉬운 이메일로 바꿔 SNS elevator_alerts 로 보냄)
SELECT
  *,
  topic(2) AS device_id
FROM 'elevator/+/event'
WHERE event = 'danger' OR event = 'fault'
