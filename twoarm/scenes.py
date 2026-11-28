"""Scenes derived from the default cell (extension, branch dhawan/testing; see docs/EXTENSIONS.md).

Every scene keeps the default cell's arms, grippers, suction cups, sensors and error model (reality.py). A derived
scene swaps only what stands in the cell: fixtures, parts, presence sensors, and its devices.

  default      the cell as given: tables A/B, two stand pairs, the bar and the beam        (S1, S2)
  s3_sort      a belt between the arms, a feeder, four sort bins and a catch bin, an overhead camera   (S3)
  s4_process   a 12 kg battery tray with a centre handle on table A, an outfeed table on A's side, and a dispensing
               process on arm B (line pressure, nozzle standoff, bead)                                 (S4)

    from twoarm import scenes; scenes.use("s3_sort")      # before building a Sim
    python -m twoarm.server --scene s3_sort
"""
from __future__ import annotations

import copy

from . import scene as S

DEFAULT = dict(fixtures=copy.deepcopy(S.FIXTURES), parts=copy.deepcopy(S.PARTS), tooling=copy.deepcopy(S.TOOLING))

#: S3 product classes: what the camera reports and what the sort rule keys on
CLASSES = {
    "box": dict(size=(0.10, 0.10, 0.08), mass=0.9, color="#3b82f6"),
    "flat": dict(size=(0.16, 0.12, 0.04), mass=0.5, color="#22c55e"),
}
POOL = 10                       # parts the feeder can put on the belt (parked off to the side until fed)
BELT_TOP = 0.75
BINS = {"bin_a1": (-0.85, 0.75), "bin_a2": (-0.85, -0.75), "bin_b1": (0.85, 0.75), "bin_b2": (0.85, -0.75)}
BIN_SIZE, BIN_WALL, BIN_H = 0.36, 0.02, 0.30


def _bin_walls(name, cx, cy):
    h, t, s = BIN_H, BIN_WALL, BIN_SIZE
    c = "#56606c"
    return {f"{name}_n": (cx, cy + s / 2 - t / 2, s, t, h, c), f"{name}_s": (cx, cy - s / 2 + t / 2, s, t, h, c),
            f"{name}_e": (cx + s / 2 - t / 2, cy, t, s - 2 * t, h, c), f"{name}_w": (cx - s / 2 + t / 2, cy, t, s - 2 * t, h, c)}


def _racks():
    return {k: v for k, v in DEFAULT["fixtures"].items() if k.startswith("rack_")}


def _tooling(a, b, slots_a, slots_b):
    return {"fitted": {"a": a, "b": b},
            "racks": {"rack_a": dict(slots=slots_a, pitch=0.27, dock_dz=0.10),
                      "rack_b": dict(slots=slots_b, pitch=0.27, dock_dz=0.10)}}


def _s3():
    fixtures = {"table_belt": (0.0, 0.0, 0.44, 2.6, BELT_TOP, "#3a3f46"), **_racks()}
    for name, (cx, cy) in BINS.items():
        fixtures.update(_bin_walls(name, cx, cy))
    parts = {}
    for i in range(POOL):
        cls = "box" if i % 2 == 0 else "flat"
        c = CLASSES[cls]
        parts[f"item{i}"] = dict(size=c["size"], mass=c["mass"], color=c["color"], cls=cls, yaw=0.0,
                                 pos=(2.6 + 0.3 * (i % 5), 2.2 + 0.3 * (i // 5), c["size"][2] / 2))
    half = BIN_SIZE / 2 - BIN_WALL
    sensors = {n: {"region": [cx - half, cx + half, cy - half, cy + half, 0.0, BIN_H]} for n, (cx, cy) in BINS.items()}
    sensors["bin_end"] = {"region": [-0.45, 0.45, -2.1, -1.31, 0.0, 0.6]}       # whatever falls off the belt's end
    conveyor = dict(fixture="table_belt", axis=(0.0, -1.0, 0.0), length=2.6, top=BELT_TOP, max_speed=0.3,
                    accel=0.5, feed_at=(None, 1.15), lanes={"left": -0.09, "right": 0.09}, mu=0.8,
                    clear_m=0.18)                                                # feeder waits for this much free belt
    camera = dict(fov=[-0.22, 0.22, -1.3, 1.3, BELT_TOP - 0.01, BELT_TOP + 0.2], period_s=0.1, latency_s=0.12,
                  pos_sigma_m=0.002, yaw_sigma_deg=1.0, miss_p=0.03)
    return dict(fixtures=fixtures, parts=parts, sensors=sensors, conveyor=conveyor, camera=camera, process=None,
                tooling=_tooling("vacuum", "vacuum", ["pneumatic", None, None], ["pneumatic", None, None]))


def _s4():
    # infeed table A as in the default cell; the outfeed mirrors it on A's side (A holds, so A also unloads)
    fixtures = {"table_a": DEFAULT["fixtures"]["table_a"], "table_out": (-1.05, -1.05, 0.90, 0.60, 0.75, "#8a9099"),
                **_racks()}
    # square: every edge is 0.20 m from the handle, so arm B reaches each one clear of arm A's forearm
    parts = {"tray": dict(size=(0.40, 0.40, 0.03), mass=11.2, pos=(-1.0, 1.0, 0.765), yaw=0.0, color="#94a3b8",
                          extra=[dict(name="handle", size=(0.05, 0.05, 0.08), pos=(0.0, 0.0, 0.055), mass=0.8)])}
    process = dict(arm="b", part="tray", supply_bar=4.0, min_bar=3.0, tau_s=0.15, standoff=(0.002, 0.012),
                   bead_step_m=0.003)
    return dict(fixtures=fixtures, parts=parts, sensors=None, conveyor=None, camera=None, process=process,
                tooling=_tooling("pneumatic", "dispenser", ["vacuum", None, None], ["pneumatic", None, None]))


SCENES = {"default": lambda: dict(fixtures=copy.deepcopy(DEFAULT["fixtures"]), parts=copy.deepcopy(DEFAULT["parts"]),
                                  sensors=None, conveyor=None, camera=None, process=None,
                                  tooling=copy.deepcopy(DEFAULT["tooling"])),
          "s3_sort": _s3, "s4_process": _s4}


def use(name: str):
    """Make `name` the active scene: patches twoarm.scene's FIXTURES, PARTS and the extension globals in place, so
    every module that reads them (sim, api, reality, viewer description) sees the derived cell."""
    if name not in SCENES:
        raise KeyError(f"no scene {name}; scenes are {list(SCENES)}")
    d = SCENES[name]()
    S.FIXTURES.clear()
    S.FIXTURES.update(d["fixtures"])
    S.PARTS.clear()
    S.PARTS.update(d["parts"])
    S.SCENE = name
    S.SENSORS = d["sensors"] or {f: {"top": f} for f in S.FIXTURES}
    S.CONVEYOR, S.CAMERA, S.PROCESS = d["conveyor"], d["camera"], d["process"]
    S.TOOLING = d["tooling"]
    return name
