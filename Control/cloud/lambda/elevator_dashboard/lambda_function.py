"""엘리베이터 안전 대시보드 — 페이지와 API 를 Lambda 함수 URL 하나로 제공한다.

    GET /                      대시보드 페이지 (index.html, 토큰 없이 열림. 데이터는 API 가 토큰을 확인)
    GET /?demo=1               가짜 데이터로 화면만 보기 (AWS 데이터 없이)
    GET /api/overview          엘리베이터 목록: 현재 상태(elevator_status) + 온라인 여부 + 마지막 이벤트
    GET /api/events?device=…   이벤트 이력 (최신순) + 클립·사진 임시 링크 (15분)

요청 헤더 x-token 으로 토큰 확인 (환경 변수 TOKEN, elevator_clip_link 와 같은 값을 써도 된다).
환경 변수: TOKEN, BUCKET, EVENTS_TABLE(기본 elevator_events), STATUS_TABLE(기본 elevator_status)
실행 역할: ../../aws/iam_lambda_dashboard_policy.json (DynamoDB 읽기, clips/* 읽기)

여러 사람이 동시에 열어도 DynamoDB 를 덜 읽도록 같은 응답을 2초 동안 재사용한다 (Lambda 가 살아 있는 동안).
"""
import decimal
import hmac
import json
import os
import time

import boto3
from boto3.dynamodb.conditions import Key
from botocore.config import Config

TOKEN = os.environ["TOKEN"]
BUCKET = os.environ["BUCKET"]
REGION = os.environ.get("AWS_REGION", "ap-northeast-2")
ddb = boto3.resource("dynamodb", region_name=REGION)
events_t = ddb.Table(os.environ.get("EVENTS_TABLE", "elevator_events"))
status_t = ddb.Table(os.environ.get("STATUS_TABLE", "elevator_status"))
s3 = boto3.client("s3", region_name=REGION, endpoint_url=f"https://s3.{REGION}.amazonaws.com",
                  config=Config(signature_version="s3v4", s3={"addressing_style": "virtual"}))

with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "index.html"), encoding="utf-8") as f:
    HTML = f.read()

_cache = {}
CACHE_S = 2.0
LINK_S = 900


def _num(o):
    if isinstance(o, decimal.Decimal):
        return int(o) if o == int(o) else float(o)
    raise TypeError


def _json(code, body):
    return {"statusCode": code, "headers": {"Content-Type": "application/json; charset=utf-8",
                                            "Cache-Control": "no-store"},
            "body": json.dumps(body, default=_num, ensure_ascii=False)}


def _cached(key, fn):
    hit = _cache.get(key)
    if hit and time.time() - hit[0] < CACHE_S:
        return hit[1]
    val = fn()
    _cache[key] = (time.time(), val)
    return val


def _link(key):
    return s3.generate_presigned_url("get_object", Params={"Bucket": BUCKET, "Key": key}, ExpiresIn=LINK_S)


def _last_event(device):
    r = events_t.query(KeyConditionExpression=Key("device_id").eq(device), ScanIndexForward=False, Limit=1)
    items = r.get("Items", [])
    return items[0] if items else None


def overview():
    items, kw = [], {}
    while True:                                        # 기기 수 × 2 줄뿐이라 Scan 으로 충분
        r = status_t.scan(**kw)
        items += r.get("Items", [])
        if "LastEvaluatedKey" not in r:
            break
        kw["ExclusiveStartKey"] = r["LastEvaluatedKey"]
    devs = {}
    for it in items:
        d = devs.setdefault(it["device_id"], {"device_id": it["device_id"], "status": None,
                                              "online": None, "presence_ts": None})
        if it.get("kind") == "status":
            d["status"] = {k: v for k, v in it.items() if k not in ("device_id", "kind")}
        elif it.get("kind") == "presence":
            d["online"] = it.get("presence") == "connected"
            d["presence_ts"] = it.get("presence_ts")
    for d in devs.values():
        d["last_event"] = _last_event(d["device_id"])
    out = sorted(devs.values(), key=lambda d: d["device_id"])

    def recent(d):
        e = d["last_event"]
        return (e or {}).get("timestamp") or (d["status"] or {}).get("updated_at") or 0
    latest = max(out, key=recent)["device_id"] if out else None
    return {"server_ts": int(time.time() * 1000), "devices": out, "latest": latest}


def events(device, limit):
    r = events_t.query(KeyConditionExpression=Key("device_id").eq(device), ScanIndexForward=False, Limit=limit)
    items = r.get("Items", [])
    for e in items:
        k = e.get("clip_key")
        if k:
            e["clip_url"] = _link(k)
            e["thumb_url"] = _link(k[:-4] + ".jpg" if k.endswith(".mp4") else k + ".jpg")
    return {"server_ts": int(time.time() * 1000), "device_id": device, "events": items}


def lambda_handler(event, context):
    path = event.get("rawPath", "/")
    if path in ("/", "/index.html"):
        return {"statusCode": 200, "headers": {"Content-Type": "text/html; charset=utf-8",
                                               "Cache-Control": "no-cache"}, "body": HTML}
    if not path.startswith("/api/"):
        return _json(404, {"error": "not_found"})
    headers = {k.lower(): v for k, v in (event.get("headers") or {}).items()}
    if not hmac.compare_digest(headers.get("x-token", ""), TOKEN):
        return _json(403, {"error": "forbidden"})
    q = event.get("queryStringParameters") or {}
    if path == "/api/overview":
        return _json(200, _cached("overview", overview))
    if path == "/api/events":
        device = q.get("device", "")
        if not device.startswith("elevator_") or len(device) > 64:
            return _json(400, {"error": "bad_device"})
        limit = max(1, min(int(q.get("limit", "20") or 20), 50))
        return _json(200, _cached(f"events:{device}:{limit}", lambda: events(device, limit)))
    return _json(404, {"error": "not_found"})
