"""바닥 평면 좌표 — 카메라 각도와 상관없이 '문까지 실제 거리'를 재기 위한 기하.

문제
  door_geometry 는 화면 위 문틈 선까지의 '가로 거리'로 판단한다. 문이 화면 옆쪽에 보이는
  카메라(문 쪽 모서리)에서는 맞지만, 문을 정면에 가깝게 보는 카메라(안쪽 모서리)에서는
  옆걸음·몸 돌리기가 '문 쪽 이동'으로 계산되어 오탐이 난다.

방법
  카메라마다 한 번, 화면에서 문턱 양 끝(2점)과 바닥 네 모서리(4점)를 찍는다
  (Vision/tools/calibrate_floor.py). 바닥 네 모서리로 화면 → 바닥(위에서 본 평면, 미터) 변환
  행렬(호모그래피)을 만들고, 사람의 발 위치를 바닥 좌표로 바꿔 문턱까지 실제 거리를 잰다.

바닥 좌표계 (미터)
  x : 문이 있는 벽을 따라. 모서리 c0 = 0, c1 = width
  y : 문 벽에서 카 안쪽으로. 문 벽 = 0, 뒷벽 = depth
  모서리 순서: c0 = 문 벽·문턱 p1 쪽, c1 = 문 벽·문턱 p2 쪽, c2 = 뒷벽·c1 쪽, c3 = 뒷벽·c0 쪽

설정 (vision*.json 의 "floor")
  "floor": {
    "corners": [[x,y] x4],   # 화면 정규화 좌표, 위 순서
    "sill":    [[x,y] x2],   # 문턱 양 끝 (화면 정규화 좌표)
    "size_m":  [width, depth]
  }
좌표는 0~1 정규화 그대로 받는다 (화면비 보정이 필요 없음: 호모그래피가 흡수).
cv2 없이 numpy 만 쓴다 (Pi·PC 공통).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np


def homography(src: Sequence[Sequence[float]], dst: Sequence[Sequence[float]]) -> np.ndarray:
    """4점 대응으로 3x3 호모그래피 (DLT). src → dst."""
    A = []
    for (x, y), (u, v) in zip(src, dst):
        A.append([-x, -y, -1, 0, 0, 0, u * x, u * y, u])
        A.append([0, 0, 0, -x, -y, -1, v * x, v * y, v])
    _, _, vt = np.linalg.svd(np.asarray(A, dtype=np.float64))
    H = vt[-1].reshape(3, 3)
    return H / H[2, 2]


def apply_h(H: np.ndarray, xy: Sequence[float]) -> Tuple[float, float]:
    p = H @ np.array([xy[0], xy[1], 1.0])
    return float(p[0] / p[2]), float(p[1] / p[2])


@dataclass
class FloorGeometry:
    corners: Tuple[Tuple[float, float], ...]   # 화면 정규화 좌표 4점
    sill: Tuple[Tuple[float, float], ...]      # 화면 정규화 좌표 2점
    width: float = 1.6
    depth: float = 1.5

    def __post_init__(self):
        w, d = self.width, self.depth
        self.H = homography(self.corners, [(0, 0), (w, 0), (w, d), (0, d)])   # 화면 → 바닥
        self.Hinv = np.linalg.inv(self.H)                                     # 바닥 → 화면
        self.sill_f = [np.array(apply_h(self.H, p)) for p in self.sill]       # 문턱 (바닥 좌표)

    @staticmethod
    def from_config(cfg: dict) -> Optional["FloorGeometry"]:
        f = cfg.get("floor")
        if not f or len(f.get("corners", [])) != 4 or len(f.get("sill", [])) != 2:
            return None
        w, d = f.get("size_m", [1.6, 1.5])
        return FloorGeometry(tuple(map(tuple, f["corners"])), tuple(map(tuple, f["sill"])), float(w), float(d))

    # ---- 변환
    def to_floor(self, xy: Sequence[float]) -> Tuple[float, float]:
        """화면 정규화 좌표 → 바닥 좌표(미터)."""
        return apply_h(self.H, xy)

    def to_image(self, xy_m: Sequence[float]) -> Tuple[float, float]:
        """바닥 좌표(미터) → 화면 정규화 좌표."""
        return apply_h(self.Hinv, xy_m)

    # ---- 문까지 거리
    def door_distance(self, xy: Sequence[float]) -> float:
        """화면 위 바닥 점(발 위치)에서 문턱 선분까지 바닥 거리(미터). +: 카 안쪽, -: 문 바깥."""
        p = np.array(self.to_floor(xy))
        a, b = self.sill_f
        ab = b - a
        t = float(np.clip(np.dot(p - a, ab) / (np.dot(ab, ab) + 1e-12), 0.0, 1.0))
        dist = float(np.linalg.norm(p - (a + t * ab)))
        inward = np.array([-ab[1], ab[0]])                  # 문턱에 수직
        if np.dot(inward, np.array([self.width / 2, self.depth / 2]) - a) < 0:
            inward = -inward                                # 바닥 가운데 쪽이 +
        return dist if np.dot(p - a, inward) >= 0 else -dist

    def inward(self) -> np.ndarray:
        """바닥 위 '문턱에서 카 안쪽' 단위벡터."""
        a, b = self.sill_f
        n = np.array([-(b - a)[1], (b - a)[0]])
        n = n / (np.linalg.norm(n) + 1e-12)
        return n if np.dot(n, np.array([self.width / 2, self.depth / 2]) - a) >= 0 else -n

    def image_inward(self, xy: Sequence[float], aspect: float = 1.0) -> np.ndarray:
        """화면의 점 xy(바닥 위, 정규화)에서 '카 안쪽'이 화면에서 향하는 단위벡터.

        x 에 aspect 를 곱한 정사각 픽셀 단위. 측면 카메라면 door_geometry.normal 과 거의 같고,
        정면 카메라면 화면 아래쪽(카메라 쪽)을 향한다. 자세 기울기를 이 방향 기준으로 잰다.
        """
        q = np.array(self.to_floor(xy))
        p0 = np.array(self.to_image(q))
        p1 = np.array(self.to_image(q + self.inward() * 0.2))
        v = (p1 - p0) * np.array([aspect, 1.0])
        return v / (np.linalg.norm(v) + 1e-12)

    def floor_delta_inward(self, xy_a: Sequence[float], xy_b: Sequence[float]) -> float:
        """화면의 두 바닥 점 a→b 를 바닥으로 옮겼을 때 '카 안쪽' 방향 성분 (미터)."""
        d = np.array(self.to_floor(xy_b)) - np.array(self.to_floor(xy_a))
        return float(np.dot(d, self.inward()))

    # ---- 카메라가 문을 얼마나 옆에서 보는가
    def side_view_score(self) -> float:
        """바닥 가운데에서 문 쪽으로 한 걸음 갈 때 화면에서 '가로로' 움직이는 비율 (0~1).

        1 에 가까우면 문이 화면 옆쪽(측면 카메라) → 문틈 선 기준 판단이 잘 맞는다.
        0 에 가까우면 문을 정면으로 봄 → 문으로 가는 게 화면 위쪽 이동이라 문틈 가로 거리로는 틀린다.
        """
        a, b = self.sill_f
        mid = (a + b) / 2
        c = np.array([self.width / 2, self.depth / 2])
        step = (mid - c) / (np.linalg.norm(mid - c) + 1e-9) * 0.3   # 문 쪽으로 30cm
        p0, p1 = np.array(self.to_image(c)), np.array(self.to_image(c + step))
        v = p1 - p0
        return float(abs(v[0]) / (np.linalg.norm(v) + 1e-12))


if __name__ == "__main__":      # 간단한 자기 점검: python -m door_common.floor_geometry
    fg = FloorGeometry(((0.2, 0.6), (0.8, 0.6), (0.95, 0.98), (0.05, 0.98)), ((0.35, 0.6), (0.65, 0.6)))
    for name, pt in (("문턱 가운데", (0.5, 0.6)), ("바닥 가운데", fg.to_image((0.8, 0.75))), ("뒷벽 가운데", fg.to_image((0.8, 1.5)))):
        print(f"{name:8s} 화면 {tuple(round(v, 3) for v in pt)} → 문까지 {fg.door_distance(pt):+.2f} m")
    print("측면 정도:", round(fg.side_view_score(), 2), "(정면 카메라라 0 에 가까워야 함)")
