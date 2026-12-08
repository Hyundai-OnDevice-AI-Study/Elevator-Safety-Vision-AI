"""태스크별 OS 스케줄링 (Linux) — CPU 고정(affinity), 실시간 우선순위(SCHED_FIFO), nice.

e2e 의 --arch 비교용이다. 모든 함수는 실패해도 예외를 내지 않고 결과 문자열을 돌려준다
(권한이 없으면 SCHED_FIFO 는 'EPERM' 으로 남고 affinity·nice 만 적용된다).

권한: SCHED_FIFO 는 root 이거나 rtprio 한도가 있어야 한다. 한 번만 설정해 두면 된다:
    echo "$USER - rtprio 80" | sudo tee /etc/security/limits.d/90-rtprio.conf   # 다시 로그인
    또는  sudo -E .venv/bin/python run_eval.py ...

Linux 에서 pid 자리에 0 을 주면 '부르는 스레드' 하나에만 적용된다 (스레드마다 따로 설정 가능).
이미 만들어진 스레드는 영향을 받지 않고, 설정한 뒤에 만든 스레드·프로세스는 물려받는다.
"""
from __future__ import annotations

import os
from typing import Iterable, Optional

N_CPU = os.cpu_count() or 1


def cpus_safety() -> set:
    """안전 태스크(상태 결정·ESP32·빔)용 코어: 0번."""
    return {0}


def cpus_vision() -> set:
    """비전용 코어: 0번을 뺀 나머지 (4코어 Pi 면 1~3)."""
    return set(range(1, N_CPU)) or {0}


def apply(tid: int = 0, cpus: Optional[Iterable[int]] = None, fifo: Optional[int] = None,
          nice: Optional[int] = None, other: bool = False) -> str:
    """tid(0 = 지금 스레드)에 affinity · SCHED_FIFO(우선순위) · SCHED_OTHER 복귀 · nice 를 건다."""
    out = []
    if cpus is not None:
        try:
            os.sched_setaffinity(tid, set(cpus))
            out.append(f"cpu{','.join(map(str, sorted(cpus)))}")
        except OSError as e:
            out.append(f"cpu:{e.strerror}")
    if fifo is not None:
        try:
            # RESET_ON_FORK: 이 스레드가 나중에 띄우는 프로세스(비전·자세)는 보통 우선순위로 시작한다
            os.sched_setscheduler(tid, os.SCHED_FIFO | getattr(os, "SCHED_RESET_ON_FORK", 0), os.sched_param(fifo))
            out.append(f"FIFO{fifo}")
        except (OSError, AttributeError) as e:
            out.append(f"FIFO:{getattr(e, 'strerror', e) or 'EPERM'}")
    elif other:
        try:
            os.sched_setscheduler(tid, os.SCHED_OTHER, os.sched_param(0))
            out.append("OTHER")
        except (OSError, AttributeError) as e:
            out.append(f"OTHER:{getattr(e, 'strerror', e)}")
    if nice is not None:
        try:
            os.setpriority(os.PRIO_PROCESS, tid, nice)
            out.append(f"nice{nice:+d}")
        except OSError as e:
            out.append(f"nice:{e.strerror}")
    return " ".join(out) or "-"


def describe(tid: int = 0) -> str:
    """지금 걸려 있는 정책 (확인용)."""
    try:
        raw = os.sched_getscheduler(tid) & ~getattr(os, "SCHED_RESET_ON_FORK", 0)
        pol = {os.SCHED_OTHER: "OTHER", os.SCHED_FIFO: "FIFO", os.SCHED_RR: "RR"}.get(raw, "?")
        prio = os.sched_getparam(tid).sched_priority
        cpus = ",".join(map(str, sorted(os.sched_getaffinity(tid))))
        return f"{pol}{prio if pol != 'OTHER' else ''} cpu{cpus} nice{os.getpriority(os.PRIO_PROCESS, tid):+d}"
    except (OSError, AttributeError) as e:
        return f"?({e})"


def thread_tid(thread) -> Optional[int]:
    return getattr(thread, "native_id", None)
