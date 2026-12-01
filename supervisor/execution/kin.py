"""The supervisor's robot model: NOMINAL kinematics (what a controller believes), used to dry-run a skill's moves
before it is accepted: is every target reachable, and does any sampled point of the path enter a zone the arm does
not hold? (CONTRACT.md §7, zone and reach guards.)"""
from __future__ import annotations

import math

import numpy as np

from twoarm import robot as R
from twoarm import scene as S

TCP_Z = S.GRIPPER["tcp_z"]
BASE = {p: S.base_T(p) for p in S.ARMS}
BASE_INV = {p: R.inv(T) for p, T in BASE.items()}


class Unreachable(Exception):
    pass


def tool_down_T(pos, yaw_deg=0.0):
    return R.T_of(R.tool_down(math.radians(yaw_deg)), pos)


def tcp_world(arm, q):
    return BASE[arm] @ R.fk(q, TCP_Z)


def points(arm, q):
    """World points that stand for the arm's end at joints q: the tcp and the wrist flange."""
    return [tcp_world(arm, q)[:3, 3], (BASE[arm] @ R.fk(q, 0.0))[:3, 3]]


def ik_near(arm, T_world, ref):
    sols = R.ik(BASE_INV[arm] @ T_world, ref, TCP_Z)
    if not sols:
        raise Unreachable(f"arm {arm} cannot reach {np.round(T_world[:3, 3], 3).tolist()}")
    return sols[0]


def in_box(p, box):
    return all(box[k][0] <= p[i] <= box[k][1] for i, k in enumerate("xyz"))


def sweep_joint(arm, q0, q1, n=16):
    return [pt for s in np.linspace(0, 1, n) for pt in points(arm, q0 + s * (q1 - q0))], q1


def sweep_line(arm, q0, T1, n=12):
    T0 = tcp_world(arm, q0)
    pts, q = [], q0
    for s in np.linspace(0, 1, n):
        T = R.T_of(R.slerp_R(T0[:3, :3], T1[:3, :3], s), T0[:3, 3] + s * (T1[:3, 3] - T0[:3, 3]))
        q = ik_near(arm, T, q)
        pts += points(arm, q)
    return pts, q


def zone_hits(pts, zones: dict, allowed: set):
    """Names of zones (not in `allowed`) that any point lies in."""
    return sorted({z for p in pts for z, box in zones.items() if z not in allowed and in_box(p, box)})
