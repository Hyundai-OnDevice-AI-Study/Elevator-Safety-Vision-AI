"""안전 상태 머신 — 빔 · 자세 해석 · 문/카 상태를 합쳐 상태를 정하고, 제어 명령을 낸다.

입출력이 없는 순수 클래스다. 메시지를 넣으면 '나갈 메시지 목록'(StateChange, ActionCommand)이 나온다.
그래서 영상 재생 · 실시간 · 테스트에서 같은 코드를 쓴다. 시간은 메시지의 ts(monotonic 초)만 쓴다.

근거
  빔   : 카 도어와 승강장 도어 사이 틈을 가로지르는 IR 브레이크빔 2개(top, bottom).
         문이 닫힌 뒤 그 틈에 들어갈 수 있는 것은 끼인 끈뿐이므로, 빔이 끊기면 끼임으로 본다.
         카가 움직이면 끈이 틈 안에서 위아래로 쓸리며 빔을 지나가므로 '한 번이라도 끊김'을 기억한다.
  자세 : 외력에 의한 흐트러짐(수준 3). 빔이 놓친 경우를 받치는 보조 근거라 혼자서는 경고까지만 낸다.

상태 (common/door_common/messages.py StateChange)
  DOOR_OPEN      문 열림. 끼일 수 없음 → 판정 초기화, 경보 끔
  MONITORING     문 닫힘/닫히는 중, 근거 없음 → 정상 운행
  WARNING        주의 근거 (자세 흐트러짐, 문에 기댐, 반려동물이 문 앞) → 경고, 필요하면 출발 보류
  DANGER_PRE     카가 서 있을 때 빔 끊김 → 문을 다시 열어 줄을 풀어 줌 + 출발 보류
  DANGER_MOVING  카가 움직일 때 빔 끊김 → 비상정지 (문은 열 수 없음)
  FAULT          비전이 안 들어옴 · 장치 고장 → 출발 보류 (고장 난 채로 운행하지 않음)

우선순위: DANGER_MOVING > DANGER_PRE > FAULT > WARNING > MONITORING

래치
  DANGER_PRE    : 문이 열릴 때까지 유지 (빔이 다시 이어져도)
  DANGER_MOVING : 관리자 리셋(DeviceEvent kind="operator", value="reset")까지 유지.
                  rules.json state.danger_moving_reset = "door_open" 이면 문이 열릴 때 해제

출발 보류(car block_start / block_end)는 상태와 따로 관리한다.
  WARNING(일부 근거)·FAULT·DANGER_PRE 에서 카가 서 있으면 block_start, MONITORING·DOOR_OPEN 으로 돌아오면 block_end.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Set

from door_common.messages import ActionCommand, DeviceEvent, StateChange

DOOR_OPEN, MONITORING, WARNING = "DOOR_OPEN", "MONITORING", "WARNING"
DANGER_PRE, DANGER_MOVING, FAULT = "DANGER_PRE", "DANGER_MOVING", "FAULT"
STATES = (DOOR_OPEN, MONITORING, WARNING, DANGER_PRE, DANGER_MOVING, FAULT)
BEAMS = ("top", "bottom")

DEFAULT_STATE_RULES = {
    "danger_moving_reset": "manual",     # "manual": 관리자 리셋 / "door_open": 문이 열리면 해제
    "warning_hold_s": 1.5,               # 경고 근거가 사라져도 이만큼은 WARNING 유지 (깜빡임 방지)
    "warning_pose_level": 3,             # 자세 수준이 이 이상이면 경고 근거 (외력에 의한 흐트러짐)
    "warn_on_leaning": True,             # 문에 기댄 사람 → 경고 ("기대기 → 경고" 시나리오)
    "warn_on_pet_near_door": True,       # 반려동물이 문 앞에 머묾 → 경고 (2차)
    "block_on_warning": ["pose", "pet"], # 이 근거로 WARNING 이면 출발 보류 (기댐만으로는 보류 안 함)
    "notify_on_danger": True,            # 위험이면 비상 전송 (1차: 출력만)
}
DEFAULT_BEAM_RULES = {
    "settle_s": 0.3,                     # 문이 닫힌 뒤 이만큼 지나야 빔을 본다 (문 닫힘 충격으로 흔들리는 구간 제외)
    "memory_s": 2.0,                     # 빔이 한 번 끊기면 이만큼 기억한다 (움직이는 끈은 잠깐만 가림)
}

VOICE = {
    "lean": "문에 기대지 마세요.",
    "step_back": "문에서 떨어져 주세요.",
    "pet": "반려동물을 문에서 떨어뜨려 주세요.",
    "danger_pre": "위험합니다. 문을 엽니다.",
    "danger_moving": "비상 정지합니다. 움직이지 마세요.",
    "fault": "안전 장치 점검 중입니다. 잠시 기다려 주세요.",
}


@dataclass
class _Inputs:
    """상태 머신이 기억하는 최신 입력."""
    door: str = "open"                   # open / closing / closed
    car: str = "stopped"                 # stopped / moving
    pose_level: int = 0
    pose_reasons: List[str] = field(default_factory=list)
    leaning: bool = False
    pet_near: bool = False
    last_pose_ts: Optional[float] = None
    vision_bad_since: Optional[float] = None   # status 가 ok 가 아니게 된 시각
    door_closed_ts: Optional[float] = None     # 문이 closed 가 된 시각 (빔 감시 기준)
    beam_blocked: Dict[str, bool] = field(default_factory=lambda: {b: False for b in BEAMS})
    beam_last_ts: Dict[str, Optional[float]] = field(default_factory=lambda: {b: None for b in BEAMS})
    device_faults: Set[str] = field(default_factory=set)


class SafetyStateMachine:
    def __init__(self, rules: Optional[dict] = None, door: str = "open", car: str = "stopped",
                 start_ts: float = 0.0):
        rules = rules or {}
        self.r = {**DEFAULT_STATE_RULES, **{k: v for k, v in rules.get("state", {}).items() if not k.startswith("_")}}
        self.b = {**DEFAULT_BEAM_RULES, **{k: v for k, v in rules.get("beam", {}).items() if not k.startswith("_")}}
        self.vision_timeout_s = rules.get("vision_timeout_s", 1.0)
        self.inp = _Inputs(door=door, car=car, door_closed_ts=start_ts if door == "closed" else None)
        self.state = DOOR_OPEN if door == "open" else MONITORING
        self.since = start_ts
        self.warn_last_ts: Optional[float] = None
        self.warn_kinds: Set[str] = set()
        self.blocked = False
        self.start_ts = start_ts

    # ================================================================ 입력
    def on_pose(self, ts: float, level: int, reasons: List[str], leaning: bool = False,
                pet_near: bool = False, status: str = "ok") -> List[Any]:
        """PoseAnalyzer 결과 (안정 수준). status 는 입력 PoseFrame 의 status."""
        i = self.inp
        i.last_pose_ts = ts
        if status == "ok":
            i.vision_bad_since = None
            i.pose_level, i.pose_reasons, i.leaning, i.pet_near = level, list(reasons), leaning, pet_near
        else:
            i.vision_bad_since = i.vision_bad_since if i.vision_bad_since is not None else ts
            i.pose_level, i.pose_reasons, i.leaning, i.pet_near = 0, [], False, False
        return self._step(ts, f"pose:{level}")

    def on_device(self, msg: DeviceEvent) -> List[Any]:
        i = self.inp
        out: List[Any] = []
        if msg.kind == "door":
            i.door = msg.value
            if msg.value == "closed":
                i.door_closed_ts = msg.ts
            else:
                i.door_closed_ts = None
                i.beam_last_ts = {b: None for b in BEAMS}   # 문이 열리면 빔 기록 초기화
            if msg.value == "open" and self.state == DANGER_MOVING and self.r["danger_moving_reset"] == "door_open":
                out.append(ActionCommand(msg.ts, "car", "emergency_reset", {}))
        elif msg.kind == "car":
            i.car = msg.value
        elif msg.kind == "beam":
            # value: top_blocked / top_clear / bottom_blocked / bottom_clear (디바운스는 센싱 쪽에서)
            name, _, st = msg.value.partition("_")
            if name in BEAMS:
                i.beam_blocked[name] = st == "blocked"
                if st == "blocked":
                    i.beam_last_ts[name] = msg.ts
        elif msg.kind == "fault":
            if msg.value == "clear":
                i.device_faults.clear()
            else:
                i.device_faults.add(msg.value)
        elif msg.kind == "operator" and msg.value == "reset":
            if self.state == DANGER_MOVING:
                out.append(ActionCommand(msg.ts, "car", "emergency_reset", {}))   # ESP32 의 비상정지 래치 해제
                out += self._enter(msg.ts, self._target(msg.ts, ignore_latch=True), "operator_reset")
        return out + self._step(msg.ts, f"{msg.kind}:{msg.value}")

    def tick(self, now: float) -> List[Any]:
        """시간이 흘러서 생기는 변화 (비전 타임아웃, 빔 감시 시작, 경고 유지 끝남). 주기적으로 부른다."""
        return self._step(now, "tick")

    def handle(self, msg: Any) -> List[Any]:
        """메시지 하나 처리 (DeviceEvent). 자세는 on_pose 로 넣는다."""
        if isinstance(msg, DeviceEvent):
            return self.on_device(msg)
        return []

    # ================================================================ 판단
    def faults(self, now: float) -> List[str]:
        i = self.inp
        out = sorted(f"device:{f}" for f in i.device_faults)
        t_ref = i.last_pose_ts if i.last_pose_ts is not None else self.start_ts
        if now - t_ref > self.vision_timeout_s:
            out.append("vision_timeout")
        elif i.vision_bad_since is not None and now - i.vision_bad_since > self.vision_timeout_s:
            out.append("vision_error")
        return out

    def beam_hits(self, now: float) -> List[str]:
        """문이 닫히고 settle_s 가 지난 뒤, 지금 끊겨 있거나 memory_s 안에 끊겼던 빔."""
        i = self.inp
        if i.door != "closed" or i.door_closed_ts is None:
            return []
        start = i.door_closed_ts + self.b["settle_s"]
        if now < start:
            return []
        hits = []
        for b in BEAMS:
            last = i.beam_last_ts[b]
            recent = last is not None and last >= start and now - last <= self.b["memory_s"]
            if i.beam_blocked[b] or recent:
                hits.append(b)
        return hits

    def evidence(self, now: float) -> Dict[str, Any]:
        """지금 시점의 근거 요약 (StateChange.evidence 에도 들어감)."""
        i, r = self.inp, self.r
        beams = self.beam_hits(now)
        danger = [f"beam_{b}" for b in beams]
        warn = []
        if i.pose_level >= r["warning_pose_level"]:
            warn.append("pose")
        if r["warn_on_leaning"] and i.leaning:
            warn.append("lean")
        if r["warn_on_pet_near_door"] and i.pet_near:
            warn.append("pet")
        return {"danger": danger, "warning": warn, "faults": self.faults(now), "door": i.door, "car": i.car,
                "pose_level": i.pose_level, "pose_reasons": i.pose_reasons}

    def _target(self, now: float, ignore_latch: bool = False) -> str:
        i = self.inp
        ev = self.evidence(now)
        if not ignore_latch and self.state == DANGER_MOVING:
            if not (self.r["danger_moving_reset"] == "door_open" and i.door == "open"):
                return DANGER_MOVING                                   # 관리자 리셋까지 유지
        if i.door == "open":
            return FAULT if ev["faults"] else DOOR_OPEN
        if ev["danger"] or (not ignore_latch and self.state == DANGER_PRE):
            # DANGER_PRE 는 문이 열릴 때까지 유지. 그사이 카가 움직이면 DANGER_MOVING
            return DANGER_MOVING if i.car == "moving" else DANGER_PRE
        if ev["faults"]:
            return FAULT
        if ev["warning"]:
            self.warn_last_ts, self.warn_kinds = now, set(ev["warning"])
            return WARNING
        if self.warn_last_ts is not None and now - self.warn_last_ts <= self.r["warning_hold_s"]:
            return WARNING                                             # 경고 유지 시간
        return MONITORING

    # ================================================================ 전이·동작
    def _step(self, now: float, cause: str) -> List[Any]:
        out: List[Any] = []
        tgt = self._target(now)
        if tgt != self.state:
            out += self._enter(now, tgt, cause)
        out += self._update_block(now)
        return out

    def _enter(self, now: float, new: str, cause: str) -> List[Any]:
        prev, self.state, self.since = self.state, new, now
        ev = self.evidence(now)
        reason = {DANGER_MOVING: ",".join(ev["danger"]) or cause, DANGER_PRE: ",".join(ev["danger"]) or cause,
                  FAULT: ",".join(ev["faults"]) or cause, WARNING: ",".join(ev["warning"]) or "hold"}.get(new, cause)
        out: List[Any] = [StateChange(now, prev, new, reason, ev)]
        A = lambda target, action, **params: ActionCommand(now, target, action, params)
        if new in (DOOR_OPEN, MONITORING):
            self.warn_last_ts, self.warn_kinds = None, set()
            out += [A("buzzer", "off"), A("beacon", "off")]
        elif new == WARNING:
            kinds = set(ev["warning"]) or self.warn_kinds
            msg = VOICE["lean"] if kinds == {"lean"} else VOICE["pet"] if kinds == {"pet"} else VOICE["step_back"]
            out += [A("beacon", "yellow"), A("buzzer", "on", pattern="short"), A("voice", "say", text=msg)]
        elif new == DANGER_PRE:
            out += [A("door", "open"), A("buzzer", "on", pattern="continuous"), A("beacon", "red"),
                    A("voice", "say", text=VOICE["danger_pre"])]
        elif new == DANGER_MOVING:
            out += [A("car", "emergency_stop"), A("buzzer", "on", pattern="continuous"), A("beacon", "red"),
                    A("voice", "say", text=VOICE["danger_moving"])]
        elif new == FAULT:
            out += [A("beacon", "yellow", pattern="blink"), A("voice", "say", text=VOICE["fault"])]
        if new in (DANGER_PRE, DANGER_MOVING) and self.r["notify_on_danger"]:
            out.append(A("notify", "emergency", state=new, reason=reason))
        if new == FAULT:
            out.append(A("notify", "fault", reason=reason))
        return out

    def _update_block(self, now: float) -> List[Any]:
        """출발 보류: 서 있는 카를 출발시키지 않음. 상태 전이와 별개로 카 상태가 바뀔 때도 확인."""
        want = (self.state in (DANGER_PRE, FAULT) or
                (self.state == WARNING and bool(self.warn_kinds & set(self.r["block_on_warning"]))))
        if self.state == DANGER_MOVING:
            return []                            # 비상정지가 이미 카를 묶음 (해제는 리셋 때)
        if want and not self.blocked and self.inp.car == "stopped":
            self.blocked = True
            return [ActionCommand(now, "car", "block_start", {"reason": self.state})]
        if not want and self.blocked:
            self.blocked = False
            return [ActionCommand(now, "car", "block_end", {})]
        return []
