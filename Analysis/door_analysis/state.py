"""안전 상태 머신 — 빔 · 자세 해석 · 문/카 상태를 합쳐 상태를 정한다.

입출력이 없는 순수 클래스다. 메시지를 넣으면 '나갈 메시지 목록'(StateChange, ActionCommand)이 나온다.
그래서 영상 재생 · 실시간 · 테스트에서 같은 코드를 쓴다. 시간은 메시지의 ts(monotonic 초)만 쓴다.

범위: 줄·끈이 문에 낀 채로 **카가 움직이는 상황**만 다룬다 (정지 상태의 출발 보류·문 재개방은 하지 않는다).

근거
  빔   : 카 도어와 승강장 도어 사이 틈을 가로지르는 IR 브레이크빔 2개(top, bottom).
         문이 닫힌 뒤 그 틈에 들어갈 수 있는 것은 끼인 끈뿐이므로, 빔이 끊기면 끼임으로 본다.
         카가 움직이면 끈이 틈 안에서 위아래로 쓸리며 빔을 지나가므로 '한 번이라도 끊김'을 기억한다.
  비전 : 외력에 의한 자세 흐트러짐(수준 3)·반려동물이 문 앞 (state.confirm_by).

단계별 반응 (카 이동 중)
  빔 끊김 + 비전 경고 이상 → DANGER_MOVING : ESP32 비상정지 → 출발층 복귀 → 문 열림. 관리자 리셋까지 유지
  빔 끊김 + 비전 정상      → SLOW_OBSERVE  : ESP32 감속, 사람 상태를 계속 관찰
                                            비전이 경고 이상이 되면 DANGER_MOVING, 카가 서면 끝
  빔 정상 + 비전 경고 이상 → WARNING       : 경고 (Pi 의 부저·경광등·음성만)

ESP32 로는 명령 대신 상태 하나만 보낸다 (esp32_state, Control/PROTOCOL.md).
  DANGER_MOVING → "danger",  SLOW_OBSERVE → "warning",  나머지 → "normal"
  관리자 리셋(DeviceEvent kind="operator", value="reset")으로 DANGER_MOVING 이 풀리면 "danger" 가 아니게 되고,
  ESP32 는 이것을 비상정지 해제(emergency_reset)로 받아들인다.

상태 (common/door_common/messages.py StateChange)
  DOOR_OPEN      문 열림. 끼일 수 없음 → 판정 초기화, 경보 끔
  MONITORING     문 닫힘/닫히는 중, 근거 없음
  WARNING        경고 근거 (자세 흐트러짐, 문에 기댐, 반려동물이 문 앞)
  SLOW_OBSERVE   이동 중 빔만 끊김 (의심)
  DANGER_MOVING  이동 중 빔 끊김 + 비전 근거 (확정)
  FAULT          비전이 안 들어옴 · 장치 고장 → 고장 알림 (ESP32 동작은 클라우드 연동 때 정한다)

우선순위: DANGER_MOVING > SLOW_OBSERVE > FAULT > WARNING > MONITORING
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Set

from door_common.messages import ActionCommand, DeviceEvent, StateChange

DOOR_OPEN, MONITORING, WARNING = "DOOR_OPEN", "MONITORING", "WARNING"
SLOW_OBSERVE, DANGER_MOVING, FAULT = "SLOW_OBSERVE", "DANGER_MOVING", "FAULT"
STATES = (DOOR_OPEN, MONITORING, WARNING, SLOW_OBSERVE, DANGER_MOVING, FAULT)
BEAMS = ("top", "bottom")
ESP32_STATE = {DANGER_MOVING: "danger", SLOW_OBSERVE: "warning"}     # 나머지는 "normal"

DEFAULT_STATE_RULES = {
    "danger_moving_reset": "manual",     # "manual": 관리자 리셋 / "door_open": 문이 열리면 해제
    "warning_hold_s": 1.5,               # 경고 근거가 사라져도 이만큼은 WARNING 유지 (깜빡임 방지)
    "warning_pose_level": 3,             # 자세 수준이 이 이상이면 경고 근거 (외력에 의한 흐트러짐)
    "warn_on_leaning": True,             # 문에 기댄 사람 → 경고 ("기대기 → 경고" 시나리오)
    "warn_on_pet_near_door": True,       # 반려동물이 문 앞에 머묾 → 경고 (2차)
    "confirm_by": ["pose", "pet"],       # 이동 중 빔 끊김을 '확정'(→ 비상정지)하는 비전 근거. 없으면 감속·관찰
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
    "danger_moving": "비상 정지합니다. 움직이지 마세요. 출발한 층으로 돌아갑니다.",
    "slow_observe": "끼임이 의심되어 속도를 줄입니다.",
    "fault": "안전 장치 점검 중입니다.",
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
        self.start_ts = start_ts

    @property
    def esp32_state(self) -> str:
        """ESP32 로 보내는 상태: normal / warning / danger."""
        return ESP32_STATE.get(self.state, "normal")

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
        elif msg.kind == "car":
            i.car = msg.value
        elif msg.kind == "beam":
            # value: top_blocked / top_clear / bottom_blocked / bottom_clear (디바운스는 센싱 쪽에서)
            name, _, st = msg.value.partition("_")
            if name in BEAMS:
                i.beam_blocked[name] = st == "blocked"
                if st == "blocked":
                    i.beam_last_ts[name] = msg.ts
        elif msg.kind == "rescue":
            # ESP32 의 출발층 복귀 진행 (start / done / failed). 실패하면 사람이 와야 하므로 고장 알림
            if msg.value == "failed":
                out.append(ActionCommand(msg.ts, "notify", "fault", {"reason": "rescue_failed"}))
        elif msg.kind == "fault":
            if msg.value == "clear":
                i.device_faults.clear()
            else:
                i.device_faults.add(msg.value)
        elif msg.kind == "operator" and msg.value == "reset":
            if self.state == DANGER_MOVING:                        # 관리자 초기화 → ESP32 비상정지 해제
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
        # 비전 확정 근거: 지금 있거나, 경고 유지 시간 안에 있었음 (비전이 빔보다 먼저 나온 경우)
        confirm = set(r["confirm_by"])
        held = (self.warn_last_ts is not None and now - self.warn_last_ts <= r["warning_hold_s"]
                and bool(self.warn_kinds & confirm))
        vision = bool(set(warn) & confirm) or held
        return {"danger": danger, "warning": warn, "vision_confirm": vision, "faults": self.faults(now),
                "door": i.door, "car": i.car, "pose_level": i.pose_level, "pose_reasons": i.pose_reasons}

    def _target(self, now: float, ignore_latch: bool = False) -> str:
        i = self.inp
        ev = self.evidence(now)
        if not ignore_latch and self.state == DANGER_MOVING:
            if not (self.r["danger_moving_reset"] == "door_open" and i.door == "open"):
                return DANGER_MOVING                                   # 관리자 리셋까지 유지
        if i.door == "open":
            return FAULT if ev["faults"] else DOOR_OPEN
        if i.car == "moving" and (ev["danger"] or self.state == SLOW_OBSERVE):
            # SLOW_OBSERVE 는 카가 설 때까지 유지. 그사이 비전 근거가 나오면 DANGER_MOVING
            return DANGER_MOVING if ev["vision_confirm"] else SLOW_OBSERVE
        if ev["faults"]:
            return FAULT
        if ev["warning"]:
            self.warn_last_ts, self.warn_kinds = now, set(ev["warning"])
            return WARNING
        if self.warn_last_ts is not None and now - self.warn_last_ts <= self.r["warning_hold_s"]:
            return WARNING                                             # 경고 유지 시간
        return MONITORING

    # ================================================================ 전이·동작 (Pi 쪽 경보만)
    def _step(self, now: float, cause: str) -> List[Any]:
        tgt = self._target(now)
        return self._enter(now, tgt, cause) if tgt != self.state else []

    def _enter(self, now: float, new: str, cause: str) -> List[Any]:
        prev, self.state, self.since = self.state, new, now
        ev = self.evidence(now)
        beam_vision = ",".join(ev["danger"] + (["vision"] if ev["vision_confirm"] else [])) or cause
        reason = {DANGER_MOVING: beam_vision, SLOW_OBSERVE: beam_vision,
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
        elif new == SLOW_OBSERVE:
            out += [A("buzzer", "on", pattern="continuous"), A("beacon", "red"),
                    A("voice", "say", text=VOICE["slow_observe"])]
        elif new == DANGER_MOVING:
            out += [A("buzzer", "on", pattern="continuous"), A("beacon", "red"),
                    A("voice", "say", text=VOICE["danger_moving"])]
        elif new == FAULT:
            out += [A("beacon", "yellow", pattern="blink"), A("voice", "say", text=VOICE["fault"])]
        if new in (SLOW_OBSERVE, DANGER_MOVING) and self.r["notify_on_danger"]:
            out.append(A("notify", "emergency", state=new, reason=reason))
        if new == FAULT:
            out.append(A("notify", "fault", reason=reason))
        return out
