"""danger·fault 이벤트 → 사람이 읽기 쉬운 이메일 (IoT Rule elevator_alert_to_sns 의 작업으로 호출).

IoT Rule 이 넘겨주는 event 는 Pi 이벤트 JSON + device_id. 여기서 필요한 것만 골라 SNS 로 보낸다.

    제목: [DANGER] elevator_pi_01 F1 emergency stop        (SNS 이메일 제목은 ASCII 로 둔다)
    본문: 기기 · 층 · 시각(KST) · 상태 · 원인 · 조치 · 클립 링크

환경 변수
  TOPIC_ARN      SNS 주제 ARN (elevator_alerts)
  CLIP_LINK_URL  elevator_clip_link 함수 URL (https://xxxx.lambda-url.ap-northeast-2.on.aws/)
  CLIP_TOKEN     elevator_clip_link 의 TOKEN 과 같은 값 (바꾸면 둘 다 바꾼다)
실행 역할: ../../aws/iam_lambda_alert_notify_policy.json (sns:Publish)
"""
import os
from datetime import datetime, timedelta, timezone
from urllib.parse import urlencode

import boto3

KST = timezone(timedelta(hours=9))
EVENT = {"danger": ("DANGER", "위험 — 끼임 끌림 의심"), "fault": ("FAULT", "고장 — 점검 필요")}
TRIGGER = {"beam": "빔 끊김", "beam_top": "위쪽 빔 끊김", "beam_bottom": "아래쪽 빔 끊김", "vision": "비전 확인"}
ACTION = {"emergency_stop_return": ("비상정지 후 출발층 복귀", "emergency stop"),
          "fault_notify": ("점검 필요", "check device")}

sns = boto3.client("sns")


def kst(ms):
    if not isinstance(ms, (int, float)):
        return "알 수 없음"
    return datetime.fromtimestamp(ms / 1000, KST).strftime("%Y-%m-%d %H:%M:%S")


def trigger_text(trigger):
    parts = [p for p in str(trigger or "").split(",") if p]
    return " + ".join(TRIGGER.get(p, p) for p in parts) or "-"


def clip_link(key):
    base, token = os.environ.get("CLIP_LINK_URL", ""), os.environ.get("CLIP_TOKEN", "")
    if not (key and base and token):
        return None
    return f"{base.rstrip('/')}/?{urlencode({'key': key, 'token': token}, safe='/')}"


def format_alert(e):
    """(제목, 본문). 입출력 없음 (시험용으로 분리)."""
    tag, title = EVENT.get(e.get("event"), (str(e.get("event", "?")).upper(), str(e.get("event", "?"))))
    device = e.get("device_id", "?")
    floor = (e.get("car") or {}).get("floor")
    action_ko, action_en = ACTION.get(e.get("action"), (e.get("action") or "-", e.get("action") or ""))
    floor_en = f"F{floor}" if floor is not None else "F?"
    subject = f"[{tag}] {device} {floor_en} {action_en}".strip()[:99]
    lines = [
        f"[{tag}] {title}",
        "",
        f"기기   : {device}",
        f"층     : {f'{floor}층' if floor is not None else '알 수 없음'}",
        f"시각   : {kst(e.get('event_ts'))} (KST)",
        f"원인   : {trigger_text(e.get('trigger'))}",
        f"조치   : {action_ko}",
    ]
    link = clip_link(e.get("clip_key"))
    if link:
        lines += ["", "판단 근거 클립 (앞 10초 · 뒤 5초):", link,
                  "※ 업로드까지 수십 초 걸릴 수 있습니다. '클립이 아직 없거나…'가 나오면 잠시 뒤 다시 여세요."]
    lines += ["", f"이벤트 ID: {e.get('event_id', '-')}"]
    return subject, "\n".join(lines)


def lambda_handler(event, context):
    subject, body = format_alert(event)
    sns.publish(TopicArn=os.environ["TOPIC_ARN"], Subject=subject, Message=body)
    return {"subject": subject}
