"""튀는 관절 거르기 (추적 다음, PoseFrame 만들기 전에 적용).

모델이 가끔 관절 하나를 엉뚱한 곳에 찍는다. 예)
  - 고개를 돌리거나 흐릴 때 얼굴 점(코, 눈, 귀)이 몸에서 떨어져 벽이나 카트 쪽에 찍힘
  - 리드줄, 캐리어 손잡이를 팔로 착각해 손목이 한 프레임만 문 쪽으로 튐
이런 점이 PoseFrame 에 그대로 들어가면 해석 쪽에서 오경보가 날 수 있다.

세 단계로 거른다.
  1) 박스 밖 관절 버리기: 사람 박스를 margin 만큼 넓힌 범위 밖의 관절은 신뢰도를 0 으로 (= 없는 관절)
  1-2) 머리에서 떨어진 얼굴 점 버리기: 코, 눈, 귀가 어깨 가운데에서 몸 크기의 head_max 배보다 멀면 버린다.
       얼굴이 머리카락에 가려진 채 카트를 밀 때 얼굴 점이 손 쪽에 찍히는 경우 (박스 안이라 1) 로는 안 걸러짐).
       원래 모델의 얼굴 점은 99.9% 가 0.92 배 안쪽이라 정상 얼굴은 거의 안 건드린다.
       몸 크기 = max(어깨-엉덩이 길이, 어깨 너비 x 1.5). 해석 코드는 얼굴 점을 쓰지 않으므로 판정에는 영향 없음.
  2) 순간이동 막기: 같은 사람(track_id)의 같은 관절이 한 프레임 만에 몸 크기(박스 대각선)의
     max_jump 배보다 멀리 움직이면, 그 프레임은 이전 위치를 유지한다.
     진짜 빠른 움직임일 수도 있으므로 최대 max_hold 프레임까지만 유지하고, 그 뒤에는 새 위치를 받아들인다.
     → 진짜 끌림이 있어도 판단이 늦어지는 건 최대 max_hold 프레임.

좌표는 PoseFrame 과 같이 0~1 정규화 값을 받는다. 거리는 이미지 픽셀 비율(img_w, img_h)을 반영해 잰다.
"""
from __future__ import annotations

from typing import Dict, List, Optional

import numpy as np

DEFAULTS = {
    "enabled": True,
    "bbox_margin": 0.15,  # 박스 폭·높이의 15% 만큼 넓힌 범위까지는 인정
    "max_jump": 0.5,      # 한 프레임 이동이 박스 대각선의 50% 를 넘으면 순간이동으로 봄
    "max_hold": 2,        # 순간이동으로 보고 이전 위치를 유지하는 최대 연속 프레임 수
    "max_gap": 5,         # 이 프레임 수보다 오래 안 보였던 관절은 이전 위치와 비교하지 않음
    "head_max": 0.9,      # 얼굴 점이 어깨 가운데에서 몸 크기의 이 배보다 멀면 버림 (0 이면 끔)
    "kp_conf": 0.35,      # 이보다 낮은 관절은 원래 없는 관절로 보고 건드리지 않음 (해석 팀 kp_conf 와 같게)
}


class KeypointFilter:
    def __init__(self, cfg: Optional[dict] = None):
        c = {**DEFAULTS, **(cfg or {})}
        self.enabled = bool(c["enabled"])
        self.margin = float(c["bbox_margin"])
        self.max_jump = float(c["max_jump"])
        self.max_hold = int(c["max_hold"])
        self.max_gap = int(c["max_gap"])
        self.kp_conf = float(c["kp_conf"])
        self.head_max = float(c["head_max"])
        self.tracks: Dict[int, dict] = {}
        self.stats = {"out_of_box": 0, "face_off": 0, "held": 0}

    def reset(self) -> None:
        self.tracks.clear()

    def __call__(self, ids: List[int], bboxes: List[np.ndarray], kpts: List[np.ndarray], frame_idx: int,
                 img_w: int = 1, img_h: int = 1) -> List[np.ndarray]:
        """kpts: 사람마다 (17, 3) [x, y, conf] 정규화. 고친 복사본 리스트를 돌려준다."""
        if not self.enabled:
            return [np.asarray(k, dtype=np.float32) for k in kpts]
        sx, sy = float(img_w), float(img_h)
        out = []
        for tid, bb, kp in zip(ids, bboxes, kpts):
            k = np.array(kp, dtype=np.float32, copy=True)
            x1, y1, x2, y2 = (float(v) for v in bb)
            mx, my = (x2 - x1) * self.margin, (y2 - y1) * self.margin

            # 1) 박스 밖 관절 버리기
            vis = k[:, 2] >= self.kp_conf
            outside = vis & ((k[:, 0] < x1 - mx) | (k[:, 0] > x2 + mx) | (k[:, 1] < y1 - my) | (k[:, 1] > y2 + my))
            k[outside, 2] = 0.0
            self.stats["out_of_box"] += int(outside.sum())

            # 1-2) 머리에서 떨어진 얼굴 점 버리기
            if self.head_max > 0 and (k[[5, 6, 11, 12], 2] >= self.kp_conf).all():
                P = k[:, :2] * np.array([sx, sy], np.float32)
                sh = (P[5] + P[6]) / 2
                body = max(float(np.linalg.norm(sh - (P[11] + P[12]) / 2)), 1.5 * float(np.linalg.norm(P[5] - P[6])))
                if body > 1e-6:
                    far = (k[:5, 2] >= self.kp_conf) & (np.linalg.norm(P[:5] - sh, axis=1) > self.head_max * body)
                    k[:5][far, 2] = 0.0
                    self.stats["face_off"] += int(far.sum())

            # 2) 순간이동 막기
            diag = float(np.hypot((x2 - x1) * sx, (y2 - y1) * sy)) + 1e-6
            st = self.tracks.setdefault(int(tid), {"xy": np.full((len(k), 2), np.nan, np.float32),
                                                   "seen": np.full(len(k), -10**9), "hold": np.zeros(len(k), int)})
            for j in range(len(k)):
                if k[j, 2] < self.kp_conf:
                    continue
                gap = frame_idx - st["seen"][j]
                if 0 < gap <= self.max_gap and not np.isnan(st["xy"][j, 0]):
                    d = float(np.hypot((k[j, 0] - st["xy"][j, 0]) * sx, (k[j, 1] - st["xy"][j, 1]) * sy))
                    if d > self.max_jump * diag * min(gap, 3) and st["hold"][j] < self.max_hold:
                        k[j, :2] = st["xy"][j]               # 이전 위치 유지 (신뢰도는 그대로)
                        st["hold"][j] += 1
                        st["seen"][j] = frame_idx
                        self.stats["held"] += 1
                        continue
                st["xy"][j] = k[j, :2]
                st["seen"][j] = frame_idx
                st["hold"][j] = 0
            out.append(k)

        # 오래 안 보인 사람 기록 정리
        for tid in [t for t, s in self.tracks.items() if frame_idx - int(s["seen"].max()) > 30]:
            del self.tracks[tid]
        return out
