# Simulator extensions (branch `dhawan/testing`): proposed as standard

Step 3a of the architecture document: sensor and actuator realism in the **default scene**, so every scenario built
on it (S1, S2, and the S3/S4 scenes derived from it) has them. Nothing existing changed name or shape:

- no existing endpoint, field or event was renamed or removed;
- three endpoints are new (below), and one event type (`vacuum`, a command) and two truth events (`suction_lost`,
  `inject`) are new in `/api/events`;
- the new error sources live in `reality.py` like the existing ones: `--ideal` (and `Reality.ideal()`, the default for
  `Sim()` in tests) has none of them, so an ideal world behaves exactly as before. The 22 original tests pass
  unchanged; `tests/test_ext.py` adds 7.
- simulation refinement means i wanted the UI's robot simulation to look like real world(accurate solid models or shapes only, not distorted shapes like we have now, while not disturbing the existing physics or setup)

## What was added to the cell

| | what | real-world counterpart |
|---|---|---|
| Presence sensors | one on each fixture top (`table_a`, `table_b`, `stand_1_l/r`, `stand_2_l/r`): on when a part's underside lies within -6…+15 mm of the top, over the top face | inductive / photoelectric part-present sensor |
| Suction cup | in the middle of each gripper, between the jaws, on a pneumatic slide: retracted it sits 50 mm above the tcp (above anything the jaws hold); extended its face is 35 mm beyond the tcp, 15 mm beyond the finger tips | combo gripper with a retractable vacuum cup |
| Vacuum | an ejector with line pressure: evacuates to -0.75 bar on a sealed cup (τ 60 ms), stays near ambient when open to air, blows off when switched off (τ 40 ms). A sealed cup holds the part rigidly (a weld, so the wrist sensor feels the part) until the **tension**, **shear** or **peel moment** passes what the cup holds at the present pressure: 120 N and 120 N × 24 mm at -0.75 bar, less as vacuum falls | vacuum generator + pressure transducer |
| Valve lag | every gripper, slide and vacuum command acts after the arm's valve lag | solenoid valve + pneumatic line |

Measured consequences (tests and scenario runs): the cup holds the 3.4 kg bar over its centre of mass and the wrist
weighs it (5.4 kg with the gripper); it peels off 150 mm from the centre (5 N·m); it cannot lift the 20.7 kg beam; a
leak drops the part; a hard stop while carrying on one cup peels the part (5–13 N·m).

## New reality factors (`GET /api/reality`, `Reality.sample(seed, only=...)`)

| factor | key | default when on |
|---|---|---|
| `valve` | `valve_lag_ms` | 30–80 ms per arm (drawn from the seed), ±10 % per command |
| `noise` | `sensor_noise` | wrist force 1 N, torque 0.05 N·m, jaw width 0.1 mm, jaw force 1 %, vacuum 0.01 bar (σ) |
| `io` | `presence_delay_ms` | 30 ms |

They are drawn after all existing factors, so a seed's other errors are unchanged. Seed 1: valve lag 73 ms on both arms.

## New endpoints

### `GET /api/io`

```json
{"ok": true, "t": 12.3,
 "presence": {"table_a": true, "table_b": false, "stand_1_l": true, "stand_1_r": true, "stand_2_l": false, "stand_2_r": false},
 "vacuum": {"a": {"cup_extended": true, "cup_retracted": false, "cup_travel_m": 0.0801, "vacuum_on": true,
                  "pressure_bar": -0.741, "valve_pending": 0}, "b": {"...": "..."}},
 "injected": {"presence_stuck": {}, "vacuum_leak": {}},
 "tooling": {"cup": {"radius": 0.02, "max_force": 120.0, "...": "..."}, "cup_face_beyond_tcp_m": 0.035}}
```

### `POST /api/arm/{a|b}/vacuum`

`{"action": "extend" | "retract" | "on" | "off", "wait"?: true}`, through the arm's valve. Reply:
`{"ok": true, "action": "on", "duration": 0.31}`. Event `vacuum {action}`. `/api/wait` now also waits for valves,
the cup slide and the vacuum to settle.

### `POST /api/inject` (test hooks: faults in the physics, not in a client)

`{"kind": "vacuum_leak", "arm": "a", "fraction": 0.6}` · `{"kind": "presence_stuck", "sensor": "stand_2_l", "value": false}` ·
`{"kind": "clear"}`. Event `inject`.

## Behaviour of existing endpoints, in a world with the new factors

- `gripper`: the jaws start moving after the valve lag; `duration` includes it.
- `state`: wrist force/torque, jaw width and squeeze carry noise; `gripper.holding` and `parts.*.held_by` include a
  part held by suction.
- Note, pre-existing: the jaw drive winds its command from the last *commanded* opening, not from where the jaws
  stopped on a part, so opening after a grip has a dead time of up to ~0.3 s. Clients must wait for the jaws to move
  (the supervisor does), or this could be changed upstream.

## Tools and the tool change (step 2, option a)

Each arm carries a tool-changer master on its flange; one TOOL is fitted to it (`twoarm/tools.py`):

| tool | has | used in |
|---|---|---|
| `pneumatic` | pneumatic parallel jaws: open/close valves, force by air pressure (AO[1], 500 N at 6 bar), sensed by switches only | default scene (both arms), S2 arm B, S4 arm A |
| `jaws` | servo (electric) parallel jaws: commanded width and force, measured width: the given simulator's original gripper, kept as a configuration | racks (default scene) |
| `vacuum` | suction cup on a pneumatic slide, no jaws | S2 arm A (after a tool change), S3 both arms |
| `dispenser` | sealant nozzle on the slide, no jaws | S4 arm B |
| `combo` | servo jaws + the cup on its slide: step 3a's combined tool, kept as a configuration | rack B (default scene) |

Every configuration stays selectable: a scene stocks or fits it (`S.TOOLING` in `twoarm/scenes.py`), a tool change
fits it from a rack, or the `fit_tool` test hook fits it directly. A pneumatic tool refuses intermediate widths
(`409 no_proportional`); `/gripper` open/close works for every jaw tool, so the standard API is unchanged.

### FANUC-style I/O (step 3)

`GET /api/io` → `signals.{a|b}` is each arm's I/O image; `POST /api/arm/{a|b}/io {"set": {"RO[1]": true, "AO[1]": 6}}`
writes outputs, which act through the same valves as the other endpoints. Only the fitted tool's signals are live.

| port | meaning |
|---|---|
| RO[1] / RO[2] | jaws close / open (double solenoid) |
| RO[3] | vacuum on |
| RO[5] | slide out |
| RO[6] | dispense on |
| AO[1] | grip pressure, bar (pneumatic force) |
| RI[1] / RI[2] | jaws open / jaws closed empty |
| RI[3] | part gripped (closing, stopped between the stops) |
| RI[4] | vacuum OK (≤ -0.5 bar) |
| RI[5] / RI[6] | slide out / in |
| RI[7] | tool locked (changer) |
| RI[8] | dispense pressure OK (≥ 3 bar) |
| AI[1] / AI[2] | vacuum / dispense line pressure, bar |

Only the fitted tool collides, holds and is drawn; a command it cannot do is refused (`409 no_jaws`, `no_cup`,
`no_slide`, `no_nozzle`). Each arm has a rack beside its base (`rack_a`, `rack_b`, three slots). A tool is released
into an empty slot or locked from a full one only with the arm at rest over the slot (tcp within 15 mm, tool down),
hand empty, through the arm's valve: `POST /api/arm/{a|b}/tool {action "release"|"lock", slot "rack_a/1"}`, event
`tool`. Sensors in `GET /api/io` → `tooling`: `fitted` (a tool-ID reading), `slots` (slot presence), `docks` (dock
poses). Test hook: `POST /api/inject {kind "fit_tool", arm, tool}` (an operator's manual change). Approximation: every
tool's geometry exists on every arm and is switched in or out at the lock; tools are not separate carried bodies
(option (b), a physical changer, is for later).

## Viewer (dhawan/testing)

The simulator's own viewer draws the world as the physics has it, so the plain viewer and the supervisor page show
the same cell: the fitted tool (jaws only when fitted; cup or nozzle on its slide, cup rim by vacuum state, nozzle
tip when dispensing), spare tools in their rack slots, composite parts' extra boxes (the tray's handle), the sealant
bead, R-30iB-style controller cabinets with teach pendants, a guard fence and a stack light (`viewer/cell.js`). The
stack light shows the simulator (red on an arm fault) unless a supervisor drives it through the overlay hook, which
now also passes `cell` to the overlay. Supervisor information (zones, ledger, FSM labels) stays in its overlay.

## Derived scenes (steps 3b and 3c): `--scene s3_sort | s4_process`

Each derived scene keeps the default cell's arms, grippers, suction cups, sensors and error model, and swaps only
what stands in the cell (`twoarm/scenes.py`). `--scene default` (the default) is the cell as given.
`GET /api/io` reports `scene`. Devices live in `twoarm/devices.py` and are inactive unless the scene defines them.

### `s3_sort` (S3: parallel pick-and-sort)

| | what |
|---|---|
| Belt | `table_belt` between the arms along y (0.44 × 2.6 m, top 0.75 m), running toward -y. It moves what lies on it by **friction**: a force toward the belt speed, at most μ·weight (μ 0.8); the belt surface itself is frictionless to the solver so that force is the only coupling. Encoder `encoder_s`. Ramps at 0.5 m/s². |
| Feeder | puts parked pool parts (`item0`…`item9`, classes `box` 0.10×0.10×0.08 m 0.9 kg / `flat` 0.16×0.12×0.04 m 0.5 kg) onto the left (x -0.09) or right (x +0.09) lane at y +1.15, when the infeed is clear |
| Bins | four sort bins (walls as fixtures) and a catch bin past the belt's end; a region presence sensor in each |
| Camera | over the belt; every 0.1 s it captures the parts in view and publishes the frame after its latency. Reports `class`, `pos`, `yaw_deg`, `size` and the encoder at capture; **never which part it is**. New reality factor `camera`: 120 ms latency, 2 mm / 1° noise, 3 % missed |
| Belief | in this scene the planner's belief of a loose part follows the part (a camera-equipped cell knows where loose parts are); the default scene keeps its given rule |

`POST /api/conveyor {speed?, feed_one? {class?, lane?}, auto? {period_s, count} | false}`; events `conveyor`
(command) and `feed` (truth).

### `s4_process` (S4: hold-and-process)

| | what |
|---|---|
| Tray | 0.40 × 0.40 × 0.03 m battery tray with a 0.05 m centre handle, 12 kg, on table A (a composite part: extra boxes in one rigid body, `part:tray:handle`) |
| Outfeed | `table_out` on arm A's side (A holds, so A also unloads; table B is out of A's reach) |
| Process | on arm B: line pressure (supply 4 bar, on/off through the valve, τ 0.15 s), a nozzle standoff sensor, and a bead laid on the tray's top face where the nozzle runs 2–12 mm above it with ≥ 3 bar; stored in the tray's frame. The nozzle rides on the gripper's slide (where the default scene has its cup): extended, 35 mm beyond the tcp and 15 mm beyond the finger tips |

`POST /api/arm/{a|b}/dispense {action "on"|"off"}`; `GET /api/bead` (segments in the tray's frame and in the world);
`POST /api/inject {kind "dispense_pressure_drop", arm, to_bar}`; event `dispense`.

Tests: `tests/test_scenes.py` (default scene unchanged; belt transport by friction and camera latency; tray held,
bead laid, no bead without pressure) and `tests/test_ext.py` (incl. a tool change at the rack). 35 tests in all.

## Open questions for upstream

- A controlled stop (`stop {"mode": "controlled"}`, decelerate along the path) would let a supervisor stop an arm
  carrying a part on suction without peeling it. Today the supervisor lets such an arm finish its current move.
- Presence sensors per fixture are generic; real cells will want sensors placed per recipe (a list in `scene.py`).
