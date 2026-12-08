"""자세 해석 — 외력에 의한 자세 흐트러짐 판단.

끈이 문에 끼었는지는 IR 브레이크빔이 직접 본다(state.py). 자세는 '사람이 외력에 흐트러졌나'만 본다.
PoseFrame(키포인트)을 시간 순서로 받아 사람마다 수준을 낸다.

  수준 0 NORMAL  : 정상
  수준 2 CAUTION : 버팀        — 상체를 문 반대쪽으로 기울인 채 유지 (bracing_against_door)
  수준 3 DANGER  : 흐트러짐    — dragged_toward_door : 걷지 않는데 몸이 기운 채 문쪽으로 빠르게 이동
                                 collapse_after_brace: 버티다가 엉덩이가 발보다 문쪽으로 갑자기 쏠림
  (수준 1 은 쓰지 않는다. 수준 번호는 상태 머신·안정화 설정과 맞추려고 그대로 둔다)

따로 내는 플래그
  leaning_on_door : 등을 문에 기댄 자세 (상태 머신이 '기대기 경고'에 씀)
  pet_near_door   : 반려동물이 문 앞에 머묾 (2차)

설계 원칙
  - 모든 거리는 '몸통 길이(어깨 중점~엉덩이 중점)'로 나눈 값이다. 몸통 길이는 최근 프레임들의
    중앙값을 써서 숙이거나 무릎을 꿇어도 기준이 흔들리지 않게 한다.
  - 모든 속도는 '몸통 길이/초'. 프레임 수가 아니라 실제 시간(ts)으로 계산하므로 FPS가 흔들려도 결과가 같다.
  - 임계값은 전부 rules.json 의 "pose" 섹션에서 읽는다.
  - 한 프레임의 판단으로 바로 수준을 올리지 않는다. 최근 n 프레임 중 k 번 이상일 때만(투표).
  - 출력 level 은 안정화(최소 지속·유지 시간)를 거친 값이고, raw_level 은 그 프레임의 순간 값이다.
    '문이 열릴 때까지 유지'는 상태 머신(state)이 맡는다.
  - 흐트러짐의 근거는 '걷지 않음 + 몸이 기울어 있음'이다. 똑바로 선 채 몸 전체가 움직이는 것
    (걸어서 다가감, 카메라 흔들림)은 외력으로 보지 않는다.
  - 기울기는 그 사람의 평소 자세(기준 기울기)에서 얼마나 벗어났는지로 본다. 비스듬한 광각 CCTV 에서는
    똑바로 선 사람도 문틈 기준으로 0.25 정도 기울어 보이기 때문이다 (cam03 실측).
    기준 기울기는 사람마다 따로, 크게 벗어나지 않은 프레임으로만 천천히 따라간다.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional, Tuple

import numpy as np

from door_common.messages import PoseFrame
from door_common import keypoints as K
from door_common.door_geometry import DoorGeometry
from .smoothing import KeypointSmoother
from .stabilizer import Stabilizer

LEVEL_NAMES = {0: "NORMAL", 1: "OBSERVE", 2: "CAUTION", 3: "DANGER"}

HUG_SPAN = 0.6  # 두 손목 간격 / 몸통 이하
HUG_SIDE = 0.6  # 손목이 몸통 가운데에서 가로로 이 이하

DEFAULT_RULES = {
    "kp_conf": 0.35,  # 이보다 신뢰도가 낮은 키포인트는 없는 것으로 본다
    "window_s": 1.5,  # 판단에 쓰는 최근 시간 창
    "vel_window_s": 0.5,  # 속도 계산 구간
    "lean_away": 0.10,  # 기준 기울기에서 이만큼(sin) 벗어나면 '기울어짐'. 문 반대쪽으로 유지되면 '버팀'
    "lean_base_tau_s": 3.0,  # 기준 기울기가 평소 자세를 따라가는 시간 상수 (lean_away 절반 이내로 벗어난 프레임만 반영)
    "brace_s": 0.4,  # 버팀 자세 최소 지속 시간
    "drag_speed": 0.3,  # 엉덩이가 문쪽으로 움직이는 속도 / (몸통/초)
    "brace_memory_s": 1.0,  # 최근 이 시간 안에 버팀이 있었으면 '기울어짐'으로 본다
    "gait_s": 1.5,  # 걷기 판정 창
    "gait_amp": 0.05,  # 문 방향 발목 간격이 평균에서 이만큼(몸통 단위) 벗어나야 '한 발 내딛음'으로 셈
    "gait_rate_max": 1.0,  # 초당 걸음 수가 이보다 많으면 '걷는 중'. 발이 안 보이면 '모름'(걷지 않는 것으로 봄)
    "collapse_recent_s": 1.0,  # 최근 이 시간 안에 버팀이 있었고
    "collapse_jump": 0.30,  # 엉덩이가 발보다 문쪽으로 이만큼 갑자기 쏠리면 → 무너짐
    "collapse_vote_k": 2,  # 무너짐은 짧은 사건 → n 프레임 중 2번이면 인정
    "back_lean_dist": 0.25,  # 어깨 중점이 문틈에서 이 안이면 '등을 기댐' 후보
    "vote_k": 3,
    "vote_n": 5,
    "track_timeout_s": 1.0,
    "smooth": True,  # One Euro 필터로 키포인트 떨림 제거
    "smooth_min_cutoff": 1.5,
    "smooth_beta": 5.0,
    "smooth_max_gap_s": 0.3,  # 관절이 이보다 오래 안 보였다 나타나면 그 관절 필터를 새로 시작
    "stabilize": True,  # 수준 안정화. level = 안정 수준, raw_level = 순간 수준
    "stab_min_on_s": [
        0.0,
        0.2,
        0.2,
        0.0,
    ],  # 수준 0~3: 이만큼 계속돼야 켜짐. DANGER 는 투표가 이미 걸러서 0
    "stab_hold_s": [
        0.0,
        1.0,
        1.5,
        2.0,
    ],  # 수준 0~3: 켜진 뒤 raw 가 내려가도 이만큼 유지
    "torso_median_n": 31,  # 몸통 길이 = 최근 n 프레임(좌우 짝이 다 보인 프레임)의 중앙값
    "lean_base_still_s": 0.0,  # >0: 엉덩이가 거의 안 움직이고 기울기가 일정한 채 이 시간이 지나면 그 자세를 평소 기울기로 다시 잡음 (0=끔)
    "still_speed": 0.1,  # 이보다 느리면 '가만히 있음' (몸통/초)
    "rise_delta": 0.0,  # >0: 문쪽으로 숙였던 상체가 0.5초 사이 이만큼 펴지는 중이면(일어나는 동작) 끌림으로 보지 않음 (0=끔)
    "rise_bent_lean": 0.0, # >0: 0.5초 전 상체가 문쪽으로 이만큼 이상 숙여져 있었으면 '일어서는 중'으로 보고 끌림 판정 제외 (웅크린 채 처음 잡힌 사람 대응). 0=끔
    "drag_speed_nogait": None,  # 발이 안 보여 걷는지 모를 때 끌림 속도 기준 (None=drag_speed 와 같음)
    "yank_lean": 0.12,  # 0.3초 사이 상체가 문 반대쪽으로 이만큼 젖혀지고
    "yank_reach": 1.1,  # 손목이 어깨보다 이만큼(몸통 단위) 문쪽에 있으면 '확 당김' (3단계)
    "spread_ratio": 2.5,  # >0: 두 손목이 어깨 높이에서 몸통의 이 배수 이상 벌어지면 '양팔 벌림'(회전·춤) (0=끔)
    "spread_window_s": 1.5,  # 최근 이 시간 안에 양팔 벌림이 있었으면 수준을 최대 CAUTION(2)으로 제한
    "back_lean_floor_m": 0.35,  # [바닥 보정 시] 발이 문턱에서 이 거리(m) 안일 때만 "문에 기댐"으로 본다
    "floor_torso_m": 0.5,  # [바닥 보정 시] 바닥 거리(m)를 몸통 단위로 바꿀 때 쓰는 몸통 길이(m). drag_speed 등 기존 임계값을 그대로 쓰려고
}


# --------------------------------------------------------------- 기하 도우미
def _pt(kp: np.ndarray, i: int, conf: float) -> Optional[np.ndarray]:
    return kp[i, :2] if kp[i, 2] >= conf else None


def _mid(a, b):
    if a is None or b is None:
        return a if b is None else b
    return (a + b) / 2


def slope(ts: np.ndarray, vs: np.ndarray) -> float:
    """최소제곱 기울기(단위/초). 점이 2개 미만이면 0."""
    if len(ts) < 2 or ts[-1] - ts[0] < 1e-3:
        return 0.0
    t = ts - ts.mean()
    return float(np.dot(t, vs - vs.mean()) / (np.dot(t, t) + 1e-12))


def gait_rate(
    samples: List[Tuple[float, Optional[float]]], amp: float
) -> Optional[float]:
    """초당 걸음 수. samples: [(ts, gait_sig)]. 보이는 점이 4개 미만이면 None(모름).

    평균을 뺀 신호가 +amp 위와 -amp 아래를 오갈 때마다 1번 뒤집힘으로 세고, 뒤집힘 2번 = 1걸음.
    """
    pts = [(t, v) for t, v in samples if v is not None]
    if len(pts) < 4:
        return None
    t = np.array([p[0] for p in pts])
    v = np.array([p[1] for p in pts])
    v = v - v.mean()
    state = flips = 0
    for x in v:
        if x > amp and state <= 0:
            flips += state != 0
            state = 1
        elif x < -amp and state >= 0:
            flips += state != 0
            state = -1
    span = t[-1] - t[0]
    return flips / (2.0 * span) if span > 0 else None


# --------------------------------------------------------------- 프레임별 측정값
@dataclass
class Measure:
    ts: float
    torso: float  # 몸통 길이 (정규화 좌표)
    d_hip: Optional[float]  # 엉덩이 중점 → 문틈 거리 / 몸통 (+: 카 안쪽)
    d_sh: Optional[float]  # 어깨 중점
    wrists: Dict[str, float]  # arm → 손목의 문틈 거리 / 몸통
    lean: Optional[float]  # 상체 기울기 sin. +: 문 반대쪽(카 안쪽)으로 기욺
    d_ank: Optional[float] = (
        None  # 두 발목 중점 → 문틈 거리 / 몸통 (두 발목 다 보일 때만)
    )
    gait_sig: Optional[float] = (
        None  # (왼 발목 - 오른 발목) 의 문 방향 성분 / 몸통. 걸으면 +/- 로 번갈아 바뀜
    )
    wrist_span: Optional[float] = (
        None  # 두 손목 가로 간격 / 몸통 (두 손목이 어깨 높이 근처일 때만)
    )
    hug: bool = False  # 두 손목이 가슴 앞에 모여 있음 = 뭔가를 안고 있음 (강아지, 가방)
    d_floor: Optional[float] = (
        None  # [바닥 보정 시] 발 위치 → 문턱 '바닥 거리' / floor_torso_m. 문쪽 이동 속도는 이걸로 잰다
    )


def measure(
    kp: np.ndarray,
    ts: float,
    door: DoorGeometry,
    conf: float,
    torso_hist: Optional[Deque[float]] = None,
    aspect: float = 1.0,
    floor_torso_m: float = 0.5,
) -> Optional[Measure]:
    """한 프레임의 측정값.

    - 몸통 길이는 최근 값들의 중앙값(torso_hist). 숙이거나 무릎을 꿇어 한 프레임의 몸통이
      짧아 보여도 정규화 기준이 흔들리지 않는다.
    - 엉덩이·어깨 위치와 상체 기울기는 좌우 짝이 모두 보일 때만 계산한다. 한쪽만 보일 때
      그 점을 중점 대신 쓰면 중점이 한쪽으로 쏠려 가짜 '버팀'이나 가짜 '이동'이 생긴다.
    """
    ls, rs = _pt(kp, K.L_SHOULDER, conf), _pt(kp, K.R_SHOULDER, conf)
    lh, rh = _pt(kp, K.L_HIP, conf), _pt(kp, K.R_HIP, conf)
    sh, hip = _mid(ls, rs), _mid(lh, rh)
    if sh is None or hip is None:
        return None  # 몸통이 안 보이면 이 프레임은 판단하지 않는다
    full = ls is not None and rs is not None and lh is not None and rh is not None
    torso_now = float(np.linalg.norm(sh - hip))
    if torso_hist is not None and full and torso_now >= 1e-3:
        torso_hist.append(torso_now)
    torso = float(np.median(torso_hist)) if torso_hist else torso_now
    if torso < 1e-3:
        return None
    wrists = {}
    for name, arm in K.ARMS.items():
        w = _pt(kp, arm[2], conf)
        if w is not None:
            wrists[name] = door.signed_distance(w) / torso
    la, ra = _pt(kp, K.L_ANKLE, conf), _pt(kp, K.R_ANKLE, conf)
    fl = getattr(door, "floor", None)
    # 바닥 보정이 있으면 '문 쪽'을 화면 문틈 선 대신 바닥에서 계산한다 (카메라 각도와 무관).
    # 발 위치(두 발목 중점) → 정규화 좌표로 되돌려 바닥 좌표로 변환
    # 두 발목이 다 보일 때만 쓴다 (한쪽만 보이면 발 위치가 튀어서 가짜 속도가 생김)
    foot = None
    if fl is not None and la is not None and ra is not None:
        f = (la + ra) / 2
        foot = (float(f[0] / aspect), float(f[1]))
    normal = fl.image_inward(foot, aspect) if foot is not None else door.normal
    up = sh - hip
    if foot is None:
        lean = (
            float(np.dot(up, normal) / (np.linalg.norm(up) + 1e-9)) if full else None
        )
    else:
        # 바닥 방식: 똑바로 선 자세(화면 위쪽)를 0 으로 놓고 '문 쪽' 성분을 잰다.
        # 정면 카메라는 문 쪽이 화면 위아래 방향이라 그냥 재면 서 있기만 해도 기운 것처럼 나온다
        lean = (
            float(np.dot(up / (np.linalg.norm(up) + 1e-9) - np.array([0.0, -1.0]), normal))
            if full
            else None
        )
    d_hip = (
        door.signed_distance(hip) / torso
        if (lh is not None and rh is not None)
        else None
    )
    d_sh = (
        door.signed_distance(sh) / torso
        if (ls is not None and rs is not None)
        else None
    )
    both = la is not None and ra is not None
    d_ank = door.signed_distance((la + ra) / 2) / torso if both else None
    if fl is not None:
        # 걸음: 두 발 간격의 '카 안쪽' 성분을 바닥에서 잼 (정면 카메라에서도 앞뒤 발이 보임)
        gait_sig = (fl.floor_delta_inward((ra[0] / aspect, ra[1]), (la[0] / aspect, la[1])) / floor_torso_m
                    if both else None)
        d_floor = fl.door_distance(foot) / floor_torso_m if foot is not None else None
    else:
        gait_sig = float(np.dot(la - ra, door.normal)) / torso if both else None
        d_floor = None
    lw, rw = _pt(kp, K.L_WRIST, conf), _pt(kp, K.R_WRIST, conf)
    wrist_span = None
    if (
        lw is not None
        and rw is not None
        and abs(lw[1] - sh[1]) / torso <= 0.6
        and abs(rw[1] - sh[1]) / torso <= 0.6
    ):
        wrist_span = float(abs(lw[0] - rw[0]) / torso)
    # 안고 있음: 두 손목이 서로 가깝고, 어깨와 엉덩이 사이 높이에서 몸통 가로 범위 안에 있음
    hug = False
    if lw is not None and rw is not None and full:
        mid = (sh + hip) / 2
        hug = bool(
            np.linalg.norm(lw - rw) / torso <= HUG_SPAN
            and all(sh[1] - 0.2 * torso <= w[1] <= hip[1] for w in (lw, rw))
            and all(abs(w[0] - mid[0]) / torso <= HUG_SIDE for w in (lw, rw))
        )
    return Measure(ts, torso, d_hip, d_sh, wrists, lean, d_ank, gait_sig, wrist_span, hug, d_floor)


# --------------------------------------------------------------- 사람별 상태
@dataclass
class TrackState:
    hist: Deque[Measure] = field(default_factory=deque)
    votes: Dict[str, Deque[bool]] = field(default_factory=dict)
    last_ts: float = 0.0
    smoother: Optional[KeypointSmoother] = None
    torso_hist: Optional[Deque[float]] = None
    stab: Optional[Stabilizer] = None
    tension_ts: Optional[float] = None  # 마지막으로 '버팀'이었던 시각
    lean_base: Optional[float] = None  # 이 사람의 평소 기울기 (기준)
    lean_base_ts: Optional[float] = None
    still_since: Optional[float] = None  # 가만히 있기 시작한 시각


@dataclass
class PersonAssessment:
    track_id: int
    level: int  # 안정 수준 (stabilize=False 면 raw_level 과 같음)
    reasons: List[str]
    flags: Dict[str, bool]
    debug: Dict[str, float]
    raw_level: int = 0  # 이 프레임 규칙만으로 낸 순간 수준
    kpts: Optional[list] = None  # 판정에 실제로 쓴 키포인트 (스무딩 후, 정규화 좌표) - 화면 표시용


@dataclass
class PoseAssessment:
    ts: float
    level: int
    level_name: str
    persons: List[PersonAssessment]
    pet_near_door: bool = False


class PoseAnalyzer:
    def __init__(self, door: DoorGeometry, rules: Optional[dict] = None):
        self.door = door
        self.r = {**DEFAULT_RULES, **(rules or {})}
        self.tracks: Dict[int, TrackState] = {}
        self._pet_since: Optional[float] = None

    # ------------------------------------------------------------ 공개 API
    def update(self, pf: PoseFrame, pet_rules: Optional[dict] = None) -> PoseAssessment:
        persons = []
        aspect = pf.img_w / pf.img_h if pf.img_w > 0 and pf.img_h > 0 else 1.0
        door = self._door_for(aspect)
        visible = []
        for p in pf.persons:
            # 거울·유리에 비친 사람(발이 무시 영역 안)은 판단하지 않는다
            if self.door.in_ignore(p.keypoints, self.r["kp_conf"]):
                continue
            visible.append(p)
            kp = np.asarray(p.keypoints, dtype=np.float32)
            kp[:, 0] *= aspect  # 정규화 좌표 → 가로·세로 같은 단위
            st = self.tracks.setdefault(p.track_id, TrackState())
            if self.r["smooth"]:
                if st.smoother is None:
                    st.smoother = KeypointSmoother(
                        self.r["smooth_min_cutoff"],
                        self.r["smooth_beta"],
                        min_conf=self.r["kp_conf"],
                        max_gap_s=self.r["smooth_max_gap_s"],
                    )
                kp = st.smoother(kp, pf.ts)
            if st.torso_hist is None:
                st.torso_hist = deque(maxlen=int(self.r["torso_median_n"]))
            m = measure(kp, pf.ts, door, self.r["kp_conf"], st.torso_hist, aspect, self.r["floor_torso_m"])
            st.last_ts = pf.ts
            if m is not None:
                st.hist.append(m)
                while st.hist and pf.ts - st.hist[0].ts > self.r["window_s"]:
                    st.hist.popleft()
            pa = self._assess(p.track_id, st)
            kp_show = np.array(kp, dtype=np.float32)
            kp_show[:, 0] /= aspect  # 다시 정규화 좌표로
            pa.kpts = kp_show.tolist()
            # 양팔을 옆으로 크게 벌린 동작(회전·춤)은 끌림과 자세가 비슷해도 최대 CAUTION
            if (
                self.r["spread_ratio"] > 0
                and pa.level >= 3
                and any(
                    m.wrist_span is not None and m.wrist_span >= self.r["spread_ratio"]
                    for m in self._recent(st, self.r["spread_window_s"])
                )
            ):
                pa.level = 2
                pa.reasons.append("arms_spread")
            pa.raw_level = pa.level
            if self.r["stabilize"]:
                if st.stab is None:
                    st.stab = Stabilizer(self.r["stab_min_on_s"], self.r["stab_hold_s"])
                pa.level = st.stab.update(pf.ts, pa.raw_level)
                if pa.level > pa.raw_level:
                    pa.reasons.append(f"hold:{LEVEL_NAMES[pa.level]}")
            persons.append(pa)
        # 이번 프레임에 안 보인 사람: 추적 타임아웃 전까지는 안정 수준을 계속 낸다.
        # 끌려가며 가려지거나 검출이 한두 프레임 빠져도 수준이 바로 사라지지 않게.
        seen = {p.track_id for p in visible}
        for tid, st in list(self.tracks.items()):
            if tid in seen:
                continue
            if pf.ts - st.last_ts > self.r["track_timeout_s"]:
                del self.tracks[tid]  # 오래 안 보인 사람 정리
            elif st.stab is not None:
                lv = st.stab.update(pf.ts, 0)
                if lv > 0:
                    persons.append(
                        PersonAssessment(
                            tid,
                            lv,
                            ["not_visible", f"hold:{LEVEL_NAMES[lv]}"],
                            {},
                            {},
                            raw_level=0,
                        )
                    )

        pet_near = self._pets(pf, pet_rules or {})
        level = max([a.level for a in persons], default=0)
        return PoseAssessment(pf.ts, level, LEVEL_NAMES[level], persons, pet_near)

    def _door_for(self, aspect: float) -> DoorGeometry:
        if getattr(self, "_door_aspect", None) != aspect:
            self._door_aspect, self._door_scaled = aspect, self.door.scaled(aspect)
        return self._door_scaled

    def reset(self) -> None:
        """문이 열리면 판정을 초기화한다."""
        self.tracks.clear()
        self._pet_since = None

    # ------------------------------------------------------------ 내부
    def _vote(
        self, st: TrackState, key: str, value: bool, k: Optional[int] = None
    ) -> bool:
        q = st.votes.setdefault(key, deque(maxlen=self.r["vote_n"]))
        q.append(value)
        return sum(q) >= (self.r["vote_k"] if k is None else k)

    def _recent(self, st: TrackState, seconds: float) -> List[Measure]:
        if not st.hist:
            return []
        t_end = st.hist[-1].ts
        return [m for m in st.hist if t_end - m.ts <= seconds]

    def _assess(self, tid: int, st: TrackState) -> PersonAssessment:
        r = self.r
        dbg: Dict[str, float] = {}
        flags = {
            k: False
            for k in (
                "walking",
                "bracing",
                "dragged",
                "collapse",
                "leaning_on_door",
                "rising",
            )
        }
        if not st.hist:
            return PersonAssessment(tid, 0, ["no_valid_pose"], flags, dbg)
        cur = st.hist[-1]
        vw = self._recent(st, r["vel_window_s"])

        # ---- 걷기 여부: 문 방향 발목 간격이 +/- 로 번갈아 바뀌는 횟수
        gait = gait_rate(
            [(m.ts, m.gait_sig) for m in self._recent(st, r["gait_s"])], r["gait_amp"]
        )
        walking = gait is not None and gait > r["gait_rate_max"]
        if gait is not None:
            dbg["gait_rate"] = round(gait, 2)
        flags["walking"] = walking

        # ---- 엉덩이 속도 (문쪽 = d 감소 = 음수 기울기)
        if self.door.floor is not None:  # 바닥 보정: 발 위치의 바닥 거리로 문쪽 속도를 잰다 (옆걸음은 0)
            hip_pts = [(m.ts, m.d_floor) for m in vw if m.d_floor is not None]
        else:
            hip_pts = [(m.ts, m.d_hip) for m in vw if m.d_hip is not None]
        hip_v = (
            -slope(np.array([a for a, _ in hip_pts]), np.array([b for _, b in hip_pts]))
            if hip_pts
            else 0.0
        )
        dbg["hip_v_to_door"] = round(hip_v, 3)

        # ---- 기울기 변화 = 지금 기울기 - 평소 기울기 (+: 문 반대쪽)
        self._update_lean_base(st, cur)
        if r["lean_base_still_s"] > 0:  # 가만히 같은 자세로 있으면 그게 평소 자세
            still = abs(hip_v) < r["still_speed"] and cur.lean is not None
            st.still_since = (
                (st.still_since if st.still_since is not None else cur.ts)
                if still
                else None
            )
            if (
                st.still_since is not None
                and cur.ts - st.still_since >= r["lean_base_still_s"]
            ):
                leans = [
                    m.lean
                    for m in self._recent(st, r["lean_base_still_s"])
                    if m.lean is not None
                ]
                if leans and max(leans) - min(leans) < r["lean_away"] * 0.5:
                    if (
                        st.lean_base is not None
                        and abs(st.lean_base - float(np.median(leans)))
                        >= r["lean_away"]
                    ):
                        st.tension_ts = (
                            None  # 그동안의 '버팀'은 평소 자세를 잘못 잡아서 생긴 것
                        )
                        st.votes.pop("bracing", None)
                    st.lean_base = float(np.median(leans))
        base = st.lean_base if st.lean_base is not None else 0.0
        dlean = lambda m: None if m.lean is None else m.lean - base
        cur_d = dlean(cur)
        dbg["lean"] = round(cur.lean or 0.0, 3)
        dbg["lean_change"] = round(cur_d or 0.0, 3)

        # ---- 버팀: 상체를 문 반대쪽으로 기울인 채 유지
        brace_win = self._recent(st, r["brace_s"])
        hugging = sum(m.hug for m in brace_win) * 2 > len(brace_win)  # 창의 절반 넘게 안고 있음
        brace_now = (
            not hugging
            and cur_d is not None
            and cur_d >= r["lean_away"]
            and len(brace_win) >= 2
            and all(
                dlean(m) is not None and dlean(m) >= r["lean_away"] * 0.8
                for m in brace_win
            )
        )
        flags["bracing"] = self._vote(st, "bracing", brace_now)
        if flags["bracing"]:
            st.tension_ts = cur.ts

        # ---- 흐트러진 채 끌려감: 걷지 않는데, 몸이 기운 상태(또는 방금 버팀)로 문쪽으로 빠르게 이동
        # 똑바로 선 채 몸 전체가 움직이면(걸어서 다가감, 카메라 흔들림) 외력으로 보지 않는다.
        tilted = cur_d is not None and abs(cur_d) >= r["lean_away"]
        braced_recently = (
            st.tension_ts is not None and cur.ts - st.tension_ts <= r["brace_memory_s"]
        )
        drag_thr = (
            r["drag_speed"]
            if gait is not None or r["drag_speed_nogait"] is None
            else r["drag_speed_nogait"]
        )
        if hugging and r["drag_speed_nogait"] is not None:
            # 뭔가를 안고 있으면(두 손목이 가슴 앞) 어깨선이 가려져 기울기를 믿기 어렵다.
            # 끌림으로 보려면 더 빠르게 문 쪽으로 움직여야 한다 (실제 끌림은 금방 이 속도를 넘음)
            drag_thr = max(drag_thr, r["drag_speed_nogait"])
        rising = False  # 문쪽으로 숙였다가 펴는 중 = 일어나는 동작
        if r["rise_delta"] > 0 and cur.lean is not None:
            hist = [m for m in st.hist if m.lean is not None]
            past = [m for m in hist if 0.4 <= cur.ts - m.ts <= 0.6]
            if not past and r["rise_bent_lean"] > 0:
                # 막 잡힌 사람(웅크렸다 일어서며 처음 검출 등)은 가장 오래된 기록으로
                past = [m for m in hist if cur.ts - m.ts >= 0.15][:1]
            if past:
                d_raw = cur.lean - past[0].lean
                bent = dlean(past[0]) < 0 or (
                    r["rise_bent_lean"] > 0 and past[0].lean <= -r["rise_bent_lean"]
                )
                rising = (
                    bent
                    and (cur_d is None or cur_d < 0 or r["rise_bent_lean"] > 0)
                    and d_raw >= r["rise_delta"]
                )
                dbg["rise"] = round(d_raw, 3)
        flags["rising"] = rising
        if rising and r["rise_bent_lean"] > 0:
            # 숙인 자세는 평소 자세가 아님 → 일어선 뒤 다시 잡고, 그사이 '버팀'도 지움
            st.lean_base, st.tension_ts = None, None
            st.votes.pop("bracing", None)
        dragged_now = (
            hip_v >= drag_thr
            and not walking
            and not rising
            and (
                tilted
                or braced_recently
                # 똑바로 선 채 끌려감 (끈이 위로 당겨 몸이 기울지 않는 경우): 아주 빠를 때만 인정
                or (r.get("drag_speed_upright") is not None and hip_v >= r["drag_speed_upright"])
            )
        )
        flags["dragged"] = self._vote(st, "dragged", dragged_now)

        # ---- 버티다 무너짐: 엉덩이가 발보다 문쪽으로 갑자기 쏠림
        collapse_now = False
        com = [
            (m.ts, m.d_ank - m.d_hip)
            for m in self._recent(st, r["collapse_recent_s"])
            if m.d_ank is not None and m.d_hip is not None
        ]
        if com and cur.d_ank is not None and cur.d_hip is not None:
            jump = (cur.d_ank - cur.d_hip) - min(v for _, v in com)
            dbg["com_jump"] = round(jump, 3)
            recent_tension = (
                st.tension_ts is not None
                and cur.ts - st.tension_ts <= r["collapse_recent_s"]
            )
            collapse_now = recent_tension and jump >= r["collapse_jump"] and hip_v > 0
        flags["collapse"] = self._vote(
            st, "collapse", collapse_now, r["collapse_vote_k"]
        )

        # ---- 등을 기댐 (수준과 별개 플래그): 어깨가 문틈에 붙어 있고, 손이 몸보다 문쪽으로 나가 있지 않음
        hands_behind = all(d >= (cur.d_sh or 0) - 0.05 for d in cur.wrists.values())
        flags["leaning_on_door"] = (
            cur.d_sh is not None
            and abs(cur.d_sh) <= r["back_lean_dist"]
            and hands_behind
        )
        if self.door.floor is not None and flags["leaning_on_door"]:
            # 바닥 보정: 화면에서 어깨가 문틈 선에 겹쳐도, 발이 문턱에서 멀면 기댄 게 아니다
            # (정면 카메라에서는 문 앞 어디에 서 있든 어깨가 문틈 선에 겹쳐 보임)
            near = [m.d_floor for m in self._recent(st, 0.5) if m.d_floor is not None]
            flags["leaning_on_door"] = bool(near) and (
                min(near) * r["floor_torso_m"] <= r["back_lean_floor_m"]
            )

        # 확 당김: 팔은 문쪽으로 뻗은 채 상체가 0.3초 사이 문 반대쪽으로 확 젖혀짐 (끼인 끈을 잡아당기는 순간)
        past = [
            m for m in st.hist if 0.25 <= cur.ts - m.ts <= 0.4 and m.lean is not None
        ]
        yank_now = (
            cur.lean is not None
            and bool(past)
            and cur.lean - past[0].lean >= r["yank_lean"]
            and cur.d_sh is not None
            and bool(cur.wrists)
            and min(cur.wrists.values()) <= cur.d_sh - r["yank_reach"]
        )
        flags["yank"] = self._vote(st, "yank", bool(yank_now), 2)

        level, reasons = 0, []
        if flags["yank"]:
            level, reasons = 3, reasons + ["yanked_back"]
        if flags["dragged"]:
            level, reasons = 3, reasons + ["dragged_toward_door"]
        if flags["collapse"]:
            level, reasons = 3, reasons + ["collapse_after_brace"]
        if level < 3 and flags["bracing"]:
            level, reasons = 2, reasons + ["bracing_against_door"]
        return PersonAssessment(tid, level, reasons, flags, dbg)

    def _update_lean_base(self, st: TrackState, cur: Measure) -> None:
        """평소 기울기를 천천히 따라간다. 크게 기운 프레임(버팀·끌림 중)은 반영하지 않는다."""
        if cur.lean is None:
            return
        if st.lean_base is None:
            st.lean_base, st.lean_base_ts = cur.lean, cur.ts
            return
        dt = max(
            0.0, cur.ts - (st.lean_base_ts if st.lean_base_ts is not None else cur.ts)
        )
        st.lean_base_ts = cur.ts
        if abs(cur.lean - st.lean_base) < self.r["lean_away"] * 0.5:
            st.lean_base += min(1.0, dt / self.r["lean_base_tau_s"]) * (
                cur.lean - st.lean_base
            )

    def _pets(self, pf: PoseFrame, pr: dict) -> bool:
        """2차: 반려동물이 문 주변 영역에 일정 시간 이상 머무르면 True."""
        near = any(
            p.in_door_zone and p.score >= pr.get("min_score", 0.4) for p in pf.pets
        )
        if not near:
            self._pet_since = None
            return False
        if self._pet_since is None:
            self._pet_since = pf.ts
        return pf.ts - self._pet_since >= pr.get("dwell_s", 0.5)