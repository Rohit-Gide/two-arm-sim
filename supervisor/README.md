# Supervisor: safety and execution layer for two-arm-sim

A deterministic layer between a Physical AI (here: scripts standing in for one) and the two-arm cell:
**shield → coloured Petri net → per-arm FSM → simulator**, with a ground-truth auditor that scores how often the
ledger is wrong. Spec: [`docs/supervisor/CONTRACT.md`](../docs/supervisor/CONTRACT.md). Architecture rationale:
`../../dual_arm_fanuc_m_20i_sim_to_real_architecture (1).md`.

It uses the simulator's standard `/api` plus the additive step-3a extensions (`docs/EXTENSIONS.md`: presence sensors,
suction cup, valve lag, noise). The viewer has an opt-in overlay hook (`?overlay=<module url>`; nothing changes
without it), proposed as a standard hook.

## Run

```
source ~/robotics_simulation/.venv/bin/activate
./run.sh                              # simulator, http://127.0.0.1:8700  (realistic errors, seed 1)
python -m supervisor.server           # supervisor, http://127.0.0.1:8800  <- open this page
python -m supervisor.demos all        # or: s2 | s1 | faults | f_weak_grip | ...  (also buttons on the page)
python -m supervisor.demos cell_all   # the generated cell net: goal-driven jobs + every fault case on it
python -m supervisor.analysis         # offline proofs: the hand-written recipes, and the cell net per job
python -m supervisor.cell.cellnet default  # the world analysis and the generated net, vs the hand-written recipes
```

**The universal cell net (step 1, [`docs/supervisor/CELL_NET.md`](../docs/supervisor/CELL_NET.md)).** The
supervisor now starts with the net generated from the cell:
- **Reach:** which arm reaches which station.
- **Zones** over the shared stations.
- **Parks** outside them.
- **Skills:** PICK/PLACE by jaws or cup wherever an arm reaches; two-arm skills where both do; the process point;
  the belt.
- **A job is a goal** (Job card on the page, or `POST /sup/goal`): where each part ends up, through which stations,
  after which process steps, in which order.
- **The shield adds** the job guards and a dead-end look-ahead.
- **The planner** (`GET /sup/plan`) gives the shortest way there. The page's Run job button follows it.

The hand-written recipes (`s1_beam`, `s2_handover`, `s3_sort`, `s4_seal`) stay as proven job templates. Their
scripted scenarios and regression cases are unchanged.

The page shows the simulator's 3D view with the overlay (zones coloured by lock owner, the ledger's belief of each
part as a ghost box, FSM state per arm, supervisor mode), the live Petri net, both FSMs, every shield decision with
its reason code, events, virtual I/O, and the auditor's tiles. It has buttons for scenarios, fault injection,
recovery and the offline check.

## The four scenarios and their scenes

The simulator runs one scene at a time; start it with the scene a scenario needs, then the supervisor (it picks the
recipe for that scene):

```
./run.sh                          # S1, S2:  python -m supervisor.demos all
./run.sh --scene s3_sort          # S3:      python -m supervisor.demos s3_all     (s3, f_s3_rush)
./run.sh --scene s4_process       # S4:      python -m supervisor.demos s4_all     (s4, f_s4_pressure_drop)
python -m supervisor.server       # in each case
```

## Files

| file | what |
|---|---|
| `engine/petri.py` | coloured Petri net: typed tokens, variable binding, atomic firing, trace, invariants; offline reachability with inhibitor arcs |
| `engine/fsm.py` | the arm FSM (9 states, allowed transitions enforced) |
| `execution/adapter.py` | the only code that talks to the sim: sensor view vs ground truth, bypass and event-gap detection; virtual presence sensors |
| `execution/kin.py` | nominal kinematics for the shield's reach and zone dry-run |
| `execution/skills.py` | skill_id → step list (APPROACH / ACTION / VERIFY / RETREAT), dry-run, executor with custody watchdog and multi-sensor verification |
| `cell/world.py` | per-scene world: stations, named parts, layout hint, parks, product catalogue | when GIDE is launched we connect object registry, real world zones we would define like, this is for depiction purpose.
below recipes mean that petrinets variations, recovery, fault detection, for defined scenerios like S1-S4(depicting real use cases)
| `cell/cellnet.py` | the universal cell net: world analysis (reach, shared stations, zones, parks, tools), generated skills, comparison with the recipes |
| `cell/registry.py` | skill registration: a skill as data, checked (reach, capability, verification, dry run) and every job re-proved before it joins the net |
| `cell/goals.py` | jobs as goals: spec, job guards, work orders, the search for the dead-end look-ahead and the planner; the jobs per scene |
| `recipes/base.py` | S2 hand-over and S1 beam carry as Petri-net recipes (job templates); re-entry variants; the registry (with `cell:<scene>`) |
| `recipes/s3.py` | S3: camera tracking in the belt frame, allocation, intercept guard, missed parts, S3 auditor |
| `recipes/s4.py` | S4: tray pick/present/index/place, seam tokens, dispense with pause and resume |
| `core.py` | the supervisor: shield, runs, failure → FAULT, recovery, reconciliation, suspend/resume, zone watcher, auditor |
| `analysis.py` | offline check: every reachable state, failures included, for invariant violations and traps; per job for the cell net (parts and tool classes unfolded, the look-ahead modelled) |
| `server.py` | `/sup` API, live page, overlay, scenario runner, fault injection |
| `demos.py` | the scripted "AI": nominal and fault scenarios on the recipes; the goal-directed policy and its jobs on the cell net (`g_*`), and every fault case again on the cell net (`cell_*`) |
| `web/` | live page and 3D overlay |

## Results (26 Nov 2026, step 3a world: seed 1 errors + valve lag 73 ms + sensor noise + presence sensors, real time)

| scenario | outcome | what it shows |
|---|---|---|
| `s2` | 5 skills ok; 6 bad proposals refused (`NOT_ENABLED`, `UNREACHABLE`, 3 × `ZONE_NOT_HELD`, `ARM_NOT_READY`) | A picks by **suction**, B by jaws; B queued in `WAIT_PERMIT` starts by itself when A leaves zone H |
| `s1` | 3 coupled skills ok | both FSMs in lockstep; soft follower; zone S held by the pair |
| `f_weak_grip` | 12 N jaws: `CUSTODY_LOST` on the test lift; recovery re-finds the bar on table A; retry ok | auditor: 1 loss caught, 0 silent |
| `f_vacuum_leak` | leak at the pick: `VACUUM_NOT_VERIFIED` before lifting; leak mid-carry: `CUSTODY_LOST`, the bar drops and is re-found by the sensors | the pressure guard catches a drop as it happens |
| `f_bypass` | direct sim command → `EVT_BYPASS` → stop, suspend, tokens stale → resume reconciles → finished | no command outside the supervisor goes unnoticed |
| `f_stiff_carry` | stiff follower and a 45° turn: `collision_detect` → recovery puts B in soft float *before* the reset → `HELD@ab` → retry ok | recovery order matters; with seed 1's errors two stiff arms survive the gentle 25° carry |
| `f_event_gap` | lost events → suspend (the suction-carrying arm finishes its move instead of braking) → reconcile → finished | the ledger never runs on missed events |
| `f_stuck_sensor` | stand sensor stuck OFF in the simulator → place not verifiable → `unverified` → operator confirms | auditor counts 1 false reject (the honest cost of a bad sensor) |
| `f_zone_conflict` | move into a held zone refused while the other arm works | zone mutex at proposal time |

All 9 scenarios: 0 ledger desyncs against ground truth, 0 silent desyncs, 0 invariant violations, 0 illegal FSM
transitions. Offline: both recipes proved over every reachable state of the whole cell (S2: 483, S1: 143), failures
and recoveries included. Simulator: 29 tests (22 original, 7 for the extensions).

Correction to earlier numbers: for part of the previous step the simulator answering on :8700 was a separately started
`./run.sh --ideal`, so some runs reported as "seed 1" ran in the ideal world. Everything above was rerun with the
step-3a simulator, checked through `GET /api/reality`.

How 3a changed the supervisor: presence comes from the simulator; arm A's skills use the cup (seal, weight, custody by
pressure, vent); speed is capped while a part hangs on suction; the stop policy and recovery order of CONTRACT §7b/7c;
waits are driven by real jaw motion (valve lag, jaw dead time); the auditor judges failures 1.5 s later.

Timing, measured: firing or refusing a transition costs ~0.02–0.1 ms; a full shield decision with the kinematic
dry-run is 2–90 ms (Python). End-to-end reaction is bounded by HTTP polling (state and I/O at 30 Hz).

## Tools (step 2) and the viewer (step 4)

Every scene starts with its own tools fitted (default: pneumatic/pneumatic; S3: vacuum/vacuum; S4: pneumatic/dispenser)
and a rack per arm; the servo jaws and the combined tool stay available as configurations. Pneumatic jaws are driven
and verified through FANUC-style signals (RO/RI/AO, step 3), servo jaws by width and force. S2 now runs as the architecture document has it: a suction pick is refused (`TOOL_NOT_FITTED`), arm A changes
to the vacuum tool at its rack, then the hand-over runs. With discrete tools S3 sorted 8 of 8 in its nominal run (no
jaws to clip a neighbouring part). Offline proofs with tools as tokens: S2 1,077 states, S1 316, S3 2,260, S4 1,088.
The plain simulator viewer and the supervisor page show the same world (fitted tools, racks, cabinets, fence, stack
light, tray handle, bead); the supervisor page adds only its own information.

## Results for S3 and S4 (steps 3b/3c, seed-1 world with valve lag, noise, camera latency, real time)

| scenario | outcome |
|---|---|
| `s3` (0.06 m/s, a part every 5 s, 8 parts; many runs) | 3–8 sorted (typically 5–7), the rest missed and followed into the catch bin, 0 wrong bins, 0 desyncs; tracking error vs ground truth 2.7–3.2 mm mean, ~5 mm p95. The spread is the shared belt zone's throughput: one arm at the belt at a time |
| `f_s3_rush` (0.15 m/s, every 2 s) | 6 sorted, 2 missed; 4 intercepts refused as no longer feasible (`INTERCEPT_INFEASIBLE`); 0 failed skills |
| `s4` | 4 seams of 0.338 m (1.35 m bead), A interlocked while B seals (`NOT_ENABLED`), a 5th index refused (`ALL_SIDES_DONE`), tray placed out sealed |
| `f_s4_pressure_drop` | supply drops mid-seam → `PROCESS_PAUSE`, seam back to to-do with its progress, A keeps holding → B recovered → the seam resumes there; bead total 1.351 m, same as nominal |

All: 0 ledger desyncs, 0 invariant violations. Offline: S3 proved over 1,116 states, S4 over 261.

What building S3/S4 found (fixed, kept as lessons):
- the offline analysis caught three S4 design faults before any run: an index that borrowed zone P's free token (the
  zone had no token while the tray turned), failures that lost the seam-done records (the tray could never leave),
  and re-entry variants that dropped the recipe's failure rules;
- a part pinned on a running belt stops the parts behind it, and the planner then refuses to lift it: a pick now
  holds the belt from the cup's descent to lift-off (a conveyor interlock), and ends the moment the cup seals;
- an aborted intercept must release the cup before it leaves, or it carries off a part the ledger put back on the belt;
- a holder is matched to a part by where the part is (and who last held it), not only by "some gripper holds something";
- the shared belt zone is the throughput limit (one arm at the belt at a time); per-lane zones are the next option.
  On the cell net an arm starts a belt pick only once the part is in its reach, so neither waits inside the zone.

## Results on the cell net (step 1, 28 Nov 2026, seed-1 world, real time)

| scenario | goal | skills ok | failed (caught) | desync / silent | invariant breaks |
|---|---|---|---|---|---|
| `g_s2` job s2: the planner finds the hand-over | reached, 37 s | 4 | – | 0 / 0 | 0 |
| `g_s1` job s1: two-arm skills only (20.7 kg) | reached, 22 s | 3 | – | 0 / 0 | 0 |
| `g_s1s2` job s1s2 (bar first), then job restore | both reached, 114 s | 14 | – | 0 / 0 | 0 |
| `g_route` detour job (no recipe for it: route stand 2 then stand 1, the beam moved out of the way and back) | reached, 122 s | 16 | – | 0 / 0 | 0 |
| `cell_f_*` the 7 fault cases on the cell net | as their scripts end | – | each fault caught as on the recipes | 0 / 0 | 0 |
| `g_s4` job seal; `cell_s4`; `cell_f_s4_pressure_drop` (roles derived: A holds, B seals) | reached | 10 each | PROCESS_PAUSE, resumed | 0 / 0 | 0 |
| `g_s3` / `cell_f_s3_rush` (29 Nov: allocation to whichever arm is free, bins from the rule, windows from reach) | 8/8, 8/8 sorted, 0 wrong bins (was 5/8, 6/8 by lane) | 16 each | | 0 / 0 | 0 |

The probes are refused as intended: `GOAL_NOT_IN_JOB`, `PAYLOAD_EXCEEDED`, `GOAL_ORDER`, `VIA_INCOMPLETE`,
`PROCESS_INCOMPLETE`, `GOAL_DEAD_END` (a box offered to a flat's bin), and `GOAL_UNREACHABLE` (a goal through stand 2
while the beam, outside that job, lies there). The hand-written recipes' 13 scenarios are unchanged and clean.
The proofs: all four recipes, plus the cell net for every job (16 968 to 61 232 states). Tests: 53 (35 simulator,
18 cell net).

## The ledger follows the cell, not the recipe

Every part and station in the cell is tracked whatever recipe is loaded; the ledger is saved on every change and
re-verified from sensors on start, recipe switch (`/sup/load`, also the page's recipe menu), resume, and
continuously between tasks. Only a reset *through the supervisor* restores the layout. An object the ledger cannot
explain blocks its station as `unknown@<station>`. See CONTRACT.md §8a. Checked: S2 refuses to place on stand 2
while S1's beam is still there; a restart, a recipe switch and the viewer's own Reset button all leave the ledger
matching the cell.

## Known limits (v0.1)

- Parts are planned level with yaw 0; grasp offsets are per recipe.
- The zone check samples the TCP and wrist only; the simulator's planner still refuses link collisions.
- One suction cup per arm; picks must be over the centre of mass.
- S3 intercepts hover and descend; there is no line tracking (moving with the belt), hence the belt interlock.
- S4 coordination is at milestone boundaries (A indexes, then B processes); no continuous coordinated path.
- Telemetry is polled, not streamed. Unit tests for `engine/petri.py`, `engine/fsm.py`, `execution/adapter.py` are still to write.
