"""Grafana 이벤트 로그의 clip_key 클릭 → 5분짜리 S3 임시 링크로 이동 (Lambda 함수 URL, 인증 NONE + 토큰).

    https://<함수URL>/?key=clips/elevator_pi_01/2026/12/04/<event_id>.mp4&token=<TOKEN>

환경 변수: BUCKET (클립 버킷), TOKEN (임의 문자열. 노출되면 바꾸고 Grafana 데이터 링크도 같이 바꾼다)
실행 역할: ../../aws/iam_lambda_clip_read_policy.json (clips/* 읽기만)
"""
import hmac
import os

import boto3
from botocore.config import Config
from botocore.exceptions import ClientError

BUCKET = os.environ["BUCKET"]
TOKEN = os.environ["TOKEN"]
REGION = os.environ.get("AWS_REGION", "ap-northeast-2")
s3 = boto3.client(
    "s3",
    region_name=REGION,
    endpoint_url=f"https://s3.{REGION}.amazonaws.com",          # 리전 주소로 고정 (새 버킷의 전역 주소는 us-east-1 로 갈 수 있음)
    config=Config(signature_version="s3v4", s3={"addressing_style": "virtual"}),
)


def text(code, body):
    return {"statusCode": code, "headers": {"Content-Type": "text/plain; charset=utf-8"}, "body": body}


def lambda_handler(event, context):
    q = event.get("queryStringParameters") or {}
    key, token = q.get("key", ""), q.get("token", "")
    if not hmac.compare_digest(token, TOKEN):
        return text(403, "forbidden")
    if not key.startswith("clips/") or not key.endswith(".mp4") or ".." in key:
        return text(400, "잘못된 클립 경로")
    try:
        s3.head_object(Bucket=BUCKET, Key=key)            # 업로드가 아직 안 됐거나 실패했으면 여기서 걸림
    except ClientError:
        return text(404, "클립이 아직 없거나 업로드에 실패했습니다.")
    url = s3.generate_presigned_url("get_object", Params={"Bucket": BUCKET, "Key": key}, ExpiresIn=300)
    return {"statusCode": 302, "headers": {"Location": url}}
