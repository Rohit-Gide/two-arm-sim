"""The arm FSM of CONTRACT.md §2: one per arm, the same for every skill. Pure state, no I/O."""
from __future__ import annotations

import collections

IDLE, WAIT, APPROACH, ACTION, VERIFY, RETREAT, PAUSED, FAULT, RECOVERY = (
    "IDLE", "WAIT_PERMIT", "EXECUTE_APPROACH", "EXECUTE_ACTION", "VERIFY", "EXECUTE_RETREAT", "PAUSED", "FAULT",
    "RECOVERY")
STATES = [IDLE, WAIT, APPROACH, ACTION, VERIFY, RETREAT, PAUSED, FAULT, RECOVERY]

ALLOWED = {
    IDLE: {WAIT, APPROACH, PAUSED, FAULT},
    WAIT: {APPROACH, IDLE, PAUSED, FAULT},
    APPROACH: {ACTION, RETREAT, PAUSED, FAULT},
    ACTION: {VERIFY, RETREAT, PAUSED, FAULT},
    VERIFY: {RETREAT, IDLE, PAUSED, FAULT},
    RETREAT: {IDLE, PAUSED, FAULT},
    PAUSED: {RECOVERY, FAULT},
    FAULT: {RECOVERY},
    RECOVERY: {IDLE, FAULT},
}


class IllegalTransition(Exception):
    pass


class ArmFSM:
    def __init__(self, arm: str):
        self.arm = arm
        self.state = IDLE
        self.skill = None
        self.run = None
        self.since = 0.0
        self.history = collections.deque(maxlen=40)
        self.illegal = 0

    def to(self, new: str, t: float, why: str = ""):
        if new == self.state:
            return
        if new not in ALLOWED[self.state]:
            self.illegal += 1
            self.history.append({"t": round(t, 3), "from": self.state, "to": new, "why": "ILLEGAL: " + why})
            raise IllegalTransition(f"arm {self.arm}: {self.state} -> {new} ({why})")
        self.history.append({"t": round(t, 3), "from": self.state, "to": new, "why": why})
        self.state, self.since = new, t

    def force(self, new: str, t: float, why: str):
        """Used only for supervisor-wide stops (PAUSED/FAULT are reachable from every active state anyway)."""
        if new in ALLOWED[self.state] or new == self.state:
            self.to(new, t, why)
        else:
            self.history.append({"t": round(t, 3), "from": self.state, "to": new, "why": "forced: " + why})
            self.state, self.since = new, t

    def view(self):
        return {"arm": self.arm, "state": self.state, "skill": self.skill, "run": self.run,
                "since": round(self.since, 3), "history": list(self.history)[-12:], "illegal": self.illegal}
