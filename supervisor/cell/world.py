"""The world model per scene: what the supervisor knows about the cell before it senses anything.

this is a scene 3(two arms doing sorting job in different environments), A World holds the stations (where parts can be, how their presence is sensed, whether they hold one part or many),
the named parts it must always account for (custody), the layout HINT used after a commanded reset, the park poses,
and the product catalogue. It never comes from the simulator's ground truth: on a real cell it is the cell's
configuration (PLC station manifest, fixture drawings, SKU registry). Recipes are workflows over one World."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

#: product registry (SKU catalogue): what the supervisor knows about a part class. The camera reports `class`.
CATALOG = {
    "BAR-500x50": dict(size=[0.50, 0.05, 0.05], mass=3.4),
    "BILLET-1200x80": dict(size=[1.20, 0.08, 0.08], mass=20.7),
    "BOX-100": dict(cls="box", size=[0.10, 0.10, 0.08], mass=0.9, color="#3b82f6"),
    "FLAT-160": dict(cls="flat", size=[0.16, 0.12, 0.04], mass=0.5, color="#22c55e"),
    "TRAY-400": dict(size=[0.40, 0.40, 0.03], mass=12.0, grasp_local=[0.0, 0.0, 0.055], grasp_width=0.05),
}
SKU_OF_CLASS = {v["cls"]: k for k, v in CATALOG.items() if "cls" in v}


@dataclass
class World:
    scene: str
    stations: dict                 # name -> {xy, top, sensor (prefix of the simulator's sensors), capacity 1|None, region?}
    parts: list                    # named parts that must always be in the ledger exactly once
    nominal: Callable              # () -> [(place, part token)]: the layout hint
    parks: dict
    dynamic: bool = False          # parts appear at run time (from the camera)
    extra: dict = field(default_factory=dict)
    tools: dict = field(default_factory=lambda: {"fitted": {"a": "pneumatic", "b": "pneumatic"},
                                                 "rack": {"a": ["vacuum", "jaws"], "b": ["vacuum", "combo"]}})

    def prefix(self, st):
        return self.stations[st]["sensor"]

    @property
    def capacity(self):
        return [s for s, v in self.stations.items() if v.get("capacity") == 1]

    def target(self, st, p):
        """Where a part's centre goes on station st (its nominal spot)."""
        v = self.stations[st]
        h = (p.get("size") or [0, 0, 0])[2]
        return [v["xy"][0], v["xy"][1], round(v["top"] + h / 2, 4)]

    def truth_at(self, tp, st):
        """Auditor only: is the simulator's ground-truth part `tp` at station st?"""
        v = self.stations[st]
        if v.get("region"):
            x0, x1, y0, y1, z0, z1 = v["region"]
            x, y, z = tp["pose"]["pos"]
            return x0 <= x <= x1 and y0 <= y <= y1 and z0 <= z <= z1
        return (tp.get("resting_on") or "").startswith(v["sensor"])


def part_token(name, sku, pos, **extra):
    c = CATALOG[sku]
    return {"kind": "part", "part": name, "sku": sku, "mass": c["mass"], "size": list(c["size"]), "pos": list(pos),
            "grasp": None, "status": "verified", "evidence": {"source": "layout"}, "t": 0.0,
            **{k: c[k] for k in ("cls", "grasp_local", "grasp_width") if k in c}, **extra}


# ------------------------------------------------------------------ default cell (S1, S2)
DEFAULT_STATIONS = {
    "table_a": dict(xy=[-0.95, 1.00], top=0.75, sensor="table_a", capacity=1),
    "table_b": dict(xy=[0.95, -1.00], top=0.75, sensor="table_b", capacity=1),
    "stand_1": dict(xy=[0.00, 0.55], top=0.70, sensor="stand_1", capacity=1),
    "stand_2": dict(xy=[0.00, -0.55], top=0.70, sensor="stand_2", capacity=1),
}


def _default_nominal():
    return [("PART@table_a", part_token("bar", "BAR-500x50", [-0.95, 1.00, 0.775])),
            ("PART@stand_1", part_token("beam", "BILLET-1200x80", [0.0, 0.55, 0.74]))]


DEFAULT = World("default", DEFAULT_STATIONS, ["bar", "beam"], _default_nominal,
                {"a": [-0.45, 0.35, 1.15], "b": [0.75, -0.35, 1.15]})

# ------------------------------------------------------------------ s3_sort (S3)
_BINS = {"bin_a1": (-0.85, 0.75), "bin_a2": (-0.85, -0.75), "bin_b1": (0.85, 0.75), "bin_b2": (0.85, -0.75)}
S3_STATIONS = {n: dict(xy=list(xy), top=0.0, sensor=n, capacity=None, drop_z=0.62,
                       region=[xy[0] - 0.16, xy[0] + 0.16, xy[1] - 0.16, xy[1] + 0.16, 0.0, 0.30]) for n, xy in _BINS.items()}
S3_STATIONS["bin_end"] = dict(xy=[0.0, -1.5], top=0.0, sensor="bin_end", capacity=None,
                              region=[-0.45, 0.45, -2.1, -1.31, 0.0, 0.6])
S3 = World("s3_sort", S3_STATIONS, [], lambda: [], {"a": [-0.5, 0.0, 1.1], "b": [0.5, 0.0, 1.1]}, dynamic=True,
           tools={"fitted": {"a": "vacuum", "b": "vacuum"}, "rack": {"a": ["pneumatic"], "b": ["pneumatic"]}},
           extra=dict(belt_top=0.75, belt_axis=[0.0, -1.0, 0.0], belt_end_y=-1.30, fov_y=[-1.3, 1.3],
                      window={"a": [-0.55, 0.65], "b": [-0.55, 0.65]},       # y range where each arm intercepts
                      lane_x={"a": -0.09, "b": 0.09},
                      sort={"a": {"box": "bin_a1", "flat": "bin_a2"}, "b": {"box": "bin_b1", "flat": "bin_b2"}},
                      stage={"a": [-0.45, 0.0, 1.0], "b": [0.45, 0.0, 1.0]},
                      belt_zone={"x": [-0.3, 0.3], "y": [-1.35, 1.35], "z": [0.0, 1.2]}))

# ------------------------------------------------------------------ s4_process (S4)
S4_STATIONS = {"table_a": DEFAULT_STATIONS["table_a"],
               "table_out": dict(xy=[-1.0, -1.0], top=0.75, sensor="table_out", capacity=1)}


def _s4_nominal():
    return [("PART@table_a", part_token("tray", "TRAY-400", [-1.0, 1.0, 0.765]))]


S4 = World("s4_process", S4_STATIONS, ["tray"], _s4_nominal,
           {"a": [-0.55, 0.35, 1.15], "b": [0.75, -0.35, 1.15]},
           tools={"fitted": {"a": "pneumatic", "b": "dispenser"}, "rack": {"a": ["vacuum"], "b": ["pneumatic"]}},
           extra=dict(present=[0.0, 0.0, 1.055], seam_inset=0.015, seam_trim=0.03, standoff=0.006,
                      # the process point, for the generated cell net (cell/cellnet.py): where, with which tool, how many
                      # sides. Who holds and who processes is derived from reach, grip and tools (holder= / processor=
                      # would restrict it, as an override)
                      process={"seal": dict(point=[0.0, 0.0, 1.055], tool="nozzle", sides=4,
                                            accepts=["TRAY-400"])}))

WORLDS = {w.scene: w for w in (DEFAULT, S3, S4)}
