# Supervisor contract (v0.3: the universal cell net and jobs as goals; v0.2: step 3a sensors, suction, valve lag)

The executable spec for the safety and execution layer that sits between a Physical AI (or a demo script standing in
for one) and the two-arm cell. The architecture document explains *why*; this file says *exactly what*: states,
commands, events, token schemas, guards, and which sensor feeds each guard. Code in `supervisor/` follows this file;
when they disagree, this file is fixed first.

```
 Physical AI / demo script ──POST /sup/propose──►  SHIELD (accept | reject + reason)
                                                     │ accept = fire the skill's start transition atomically
                                                     ▼
                         PETRI NET (typed tokens: arms, zones, stations, parts)  ◄── events, sensors
                                                     │ CMD_EXECUTE_SKILL
                                                     ▼
                         ARM FSM ×2 (+ skill executor)  ── standard /api only ──►  two-arm-sim :8700
                                                     ▲
                    GROUND-TRUTH AUDITOR (reads sim truth, never feeds a guard; scores the ledger)
```

## 1. Boundaries (what may read what)

| Component | May read | Must not read |
|---|---|---|
| Guards, FSM, Petri net | the **sensor view** (§6), virtual I/O (§7), its own command log | `parts.*`, `gripper.holding`, `touching`, `arm_distance`, `grasp`/`release`/`landed` events |
| Virtual I/O (fallback only) | sim ground truth (`parts.*.resting_on`) through a delay and dropout model, when the simulator has no presence sensors | |
| Auditor | everything | (it never writes to the net) |

Anything that reaches the arms goes through the supervisor. A command the supervisor did not issue is a **bypass**
(§8).

## 2. Arm FSM

One per arm, same for every skill. Skills are `skill_id` payloads, never new states.

| State | Meaning | Document's 7 states |
|---|---|---|
| `IDLE` | ready, no skill | IDLE |
| `WAIT_PERMIT` | skill accepted in principle, waiting for its transition to become enabled (watchdog `wait_s`) | HOLDING/PAUSED |
| `EXECUTE_APPROACH` | moving to the work, part custody unchanged | EXECUTE_APPROACH |
| `EXECUTE_ACTION` | gripper / coupled motion / process | EXECUTE_ACTION |
| `VERIFY` | multi-sensor check of the expected physical result | VERIFY |
| `EXECUTE_RETREAT` | leaving the work, releasing zones on exit | EXECUTE_RETREAT |
| `PAUSED` | supervisor suspended (bypass, event gap, operator) | HOLDING/PAUSED |
| `FAULT` | skill failed or arm faulted; holds its zone locks | FAULT/RECOVERY |
| `RECOVERY` | reset fault, safe retreat, re-verify tokens | FAULT/RECOVERY |

Allowed transitions (anything else is a supervisor bug and is logged as `ILLEGAL_FSM_TRANSITION`):

```
IDLE            → WAIT_PERMIT | EXECUTE_APPROACH | PAUSED | FAULT
WAIT_PERMIT     → EXECUTE_APPROACH | IDLE | PAUSED | FAULT
EXECUTE_APPROACH→ EXECUTE_ACTION | EXECUTE_RETREAT | PAUSED | FAULT
EXECUTE_ACTION  → VERIFY | EXECUTE_RETREAT | PAUSED | FAULT
VERIFY          → EXECUTE_RETREAT | IDLE | PAUSED | FAULT
EXECUTE_RETREAT → IDLE | PAUSED | FAULT
PAUSED          → RECOVERY | FAULT
FAULT           → RECOVERY
RECOVERY        → IDLE | FAULT
```

A coupled skill (two arms, one part) drives both FSMs through the same phases together.

## 3. Commands (top-down)

`CMD_EXECUTE_SKILL` arrives as a **proposal**:

```json
POST /sup/propose
{"arm": "a" | "arms": ["a","b"], "skill": "PICK|PLACE|HOME|MOVE_TO|SYNC_GRASP|SYNC_CARRY|SYNC_RELEASE",
 "station": "table_a", "part": "bar", "params": {...}, "wait_s": 0, "source": "demo|ai|operator"}
```

- The shield picks the recipe transition matching (arms, skill, station). `wait_s > 0` lets the arm sit in
  `WAIT_PERMIT` until the transition is enabled; otherwise a disabled transition is rejected at once.
- Reply: `{"ok": true, "run": id, "transition": name}` or `{"ok": false, "reason": CODE, "detail": ...}`.

Rejection codes: `UNKNOWN_SKILL`, `NO_TRANSITION`, `ARM_NOT_READY`, `SUPERVISOR_SUSPENDED`, `NOT_ENABLED`
(with the missing input places), `ZONE_NOT_HELD` (with zone), `UNREACHABLE`, `PAYLOAD_EXCEEDED`, `PERMIT_TIMEOUT`,
`BAD_PROPOSAL`, `PART_UNVERIFIED`, `STATION_OCCUPIED`.

Operator commands: `/sup/suspend`, `/sup/resume` (reconciles, then IDLE), `/sup/recover {arm}`,
`/sup/operator/confirm {part, place}`, `/sup/reset {recipe}`.

## 4. Events (bottom-up)

`EVT_SKILL_STARTED`, `EVT_PHASE`, `EVT_ZONE_ENTERED`, `EVT_ZONE_EXITED`, `EVT_SKILL_COMPLETE`,
`EVT_SKILL_FAILED(code)`, `EVT_CUSTODY_LOST`, `EVT_ARM_FAULT`, `EVT_BYPASS`, `EVT_EVENT_GAP`,
`EVT_INVARIANT_VIOLATED`, `EVT_SUSPENDED`, `EVT_RESUMED`, `EVT_RECONCILED`.

Skill failure codes: `SIM_REFUSED(error)`, `ARM_FAULT(code)`, `GRASP_NOT_VERIFIED`, `WEIGHT_NOT_VERIFIED`,
`VACUUM_NOT_VERIFIED`, `VACUUM_NOT_VENTED`, `CUP_NOT_IN_POSITION`, `CUSTODY_LOST`, `PLACE_NOT_VERIFIED`,
`STATION_OCCUPIED`, `GRIPPER_TIMEOUT`, `FAULT_PERSISTS`, `MOVE_TIMEOUT`, `SUSPENDED`.

Every firing is traced: `(t, transition, marking_before, proposal, guard_result, marking_after, outcome)`.

## 5. Tokens (typed; the net never changes per part)

```
arm      {"kind":"arm", "arm":"a"}                                   places READY@a, FAULT@a
zone     {"kind":"zone", "zone":"H"}  /  {"kind":"zone","zone":"H","by":"a"}   places ZONE_H:free, ZONE_H:a ...
station  {"kind":"station", "station":"stand_2"}                     place  FREE@stand_2
part     {"kind":"part", "part":"bar", "sku":"BAR-500x50", "mass":3.4, "size":[0.5,0.05,0.05],
          "pos":[x,y,z] (believed centre), "grasp":{"arm":"a","dx":-0.15} | null,
          "status":"verified|unverified|stale", "evidence":{...}, "t": seconds}
          places PART@<station>, HELD@a, HELD@b, HELD@ab, PART?unverified
run      {"kind":"run", "skill":..., "vars":{...bound tokens...}}    place RUN:<transition>
```

Invariants, checked after every firing (a violation suspends the cell):

- **zone mutex** — for each zone Z: tokens in `ZONE_Z:free` + `ZONE_Z:<any arm>` = 1.
- **arm exclusivity** — each arm token is in exactly one of `READY@x`, `FAULT@x`, or a `RUN:*` binding.
- **custody conservation** — each part appears exactly once across part places, held places and run bindings.

## 6. Sensor view (what guards may use)

Per arm from `/api/state`: `status`, `fault`, `warnings`, `joints`, `joints_cmd`, `tcp.world`, `tcp_speed`,
`gripper.width`, `gripper.target`, `gripper.squeeze_n` (jaw force, as from motor current), `wrist.force/torque`,
`load_kg` (wrist weight), `payload_declared_kg`, `soft_float`, `queued_moves`, `last_done_id`.
From `/api/events`: `move_start`, `move_done`, `gripper`, `payload`, `soft_float`, `stop`, `fault`, `fault_reset`,
`reset` (controller-side; `grasp`, `release`, `landed` are contact truth and are stripped).

## 7. Guards and their sensors

| Guard | Sensor(s) | Pass when |
|---|---|---|
| Grasp stroke | `gripper.width` | within `[w-6 mm, w+4 mm]` of the part's grasp width (0 means closed on nothing) |
| Grasp force | `gripper.squeeze_n` | ≥ 50 % of the commanded force |
| Weight | `load_kg` after a 3 cm test lift | within ±max(0.6 kg, 15 %) of gripper + part share |
| Custody watchdog | `squeeze_n`, `width`, `load_kg` during every move while holding | stays in window; else `CUSTODY_LOST` |
| Release | `load_kg` | back to the gripper's own 2.0 kg ± 0.6 |
| Presence at station | the simulator's presence sensors (`GET /api/io`; §7a fallback: virtual) | reports present within 1.5 s |
| Station clear | presence sensor | empty at proposal time and again before the descent (`STATION_OCCUPIED`) |
| Suction seal | `vacuum.pressure_bar` | ≤ -0.50 bar within 1.2 s of vacuum on (`VACUUM_NOT_VERIFIED`) |
| Suction custody | `vacuum.pressure_bar` during every move | stays ≤ -0.40 bar; else `CUSTODY_LOST` |
| Vented | `vacuum.pressure_bar` | > -0.05 bar after vacuum off |
| Zone | nominal kinematics: TCP and wrist sampled along every planned segment | path never enters a zone the arm does not hold |
| Reach | nominal IK | a solution exists |
| Payload | part mass / number of holding arms | ≤ 18 kg per arm (20 kg minus gripper) |
| Arm health | `status`, `fault` | not in fault, every move ends `last_done_id ≥ id` |

### 7a. Presence sensors
With the simulator's extension (`docs/EXTENSIONS.md`) every fixture top has a presence sensor; a station is occupied
when any of its fixtures reports it. Without the extension the supervisor falls back to **virtual** sensors derived
from sim truth `resting_on` through a 60 ms delay, labelled virtual everywhere they appear.

### 7b. Suction and stops
A part on one suction cup is carried at most at joint speed 0.4 / line speed 0.3 m/s, whatever the skill asked, and
is picked over its centre of mass (one cup cannot take a moment). Stop policy: an arm carrying a part on suction
finishes the move it is in (already checked by the shield) instead of braking, because a hard brake peels the part
(measured 5-13 N.m on a 2.9 N.m cup); every other arm brakes at once (`EVT_STOP_POLICY`).

### 7c. Recovery order
Release suction that holds no vacuum and wait for the part to settle; if both arms hold one part, put the follower in
soft float; zero the payload of empty arms; reset faults and check for 0.5 s that they stay clear (3 attempts, else
`FAULT_PERSISTS`); only then move.

## 8. Integrity monitors

- **Bypass** — every `move_start` must carry an id the supervisor issued, every `gripper`/`payload`/`soft_float`/
  `stop`/`reset` event must match a command it sent. Otherwise: `EVT_BYPASS`, stop the arms, suspend, mark tokens
  `stale`.
- **Event gap** — event numbers must be consecutive; a gap (or the 200-event ring overrunning) means the ledger
  may have missed something: `EVT_EVENT_GAP`, suspend, mark tokens `stale`.
- **Resume** — `/sup/resume` reconciles every part token from sensors: held if a gripper's stroke and force match,
  else the one station whose presence sensor is on, else it stays `PART?unverified` for the operator.

## 8a. The world ledger is the cell's, never a recipe's

The ledger tracks **every part and every station in the cell**, whatever recipe is loaded. A recipe is only a
workflow over it (its initial marking holds arms and zones, nothing about parts). The ledger is never put back to
an assumed state:

| when | where the ledger comes from | then |
|---|---|---|
| supervisor start | the last ledger saved on disk (`supervisor/state/ledger.json`, written on every change); the layout only if there is none | every part `stale` → reconciled from sensors |
| recipe switch (`/sup/load`) | the current ledger, carried over | reconciled |
| reset through the supervisor (`/sup/reset`) | the layout (the sim really put the parts there) | reconciled |
| reset outside it (sim viewer's button) | bypass → suspend; on resume, the layout | reconciled |
| between tasks, continuously | sensor vs ledger every tick; a disagreement held 1 s re-reconciles that station or gripper | |

Reconciliation per part: held if a gripper's stroke and force fit it; else where the ledger last had it if that
station's presence sensor is on; else the one unexplained occupied station if exactly one; else `PART?unverified`.
An occupied station no token explains gets an `unknown@<station>` token that blocks it until an operator
identifies it (`/sup/operator/confirm`). `FREE@<station>` exists iff nothing is on, bound for, or being taken from
the station. Every PICK frees its station and every PLACE consumes its target's free token; on top of that a PLACE
needs the presence sensor to read empty at proposal time (`STATION_OCCUPIED`) and again before the descent.
A token that is not `verified` can never be bound by a skill (`PART_UNVERIFIED`).

## 9. Auditor metrics (ground truth vs ledger)

`desync_events`, `desync_seconds`, `silent_desyncs` (ledger wrong while no guard had flagged it), `detected_losses`,
`false_rejects`, `bypasses`, `event_gaps`, `proposals_accepted/rejected` by reason, `decision_ms` (shield) p50/p99.
A failure is judged 1.5 s after it, when the physics has played out. "Held" in the ground truth means carried (in that
hand and resting on nothing); "on a station" means lying there, even if loose jaws still touch it.

## 9a. Worlds and recipes per scene

A **World** (`supervisor/cell/world.py`) is what the supervisor knows about a scene before sensing: stations (fixture-top
or region sensor, one part or many), the named parts it must always account for, the layout hint, parks, and the
product catalogue (SKU → size, mass, class, grasp geometry). A recipe names its scene; loading a recipe whose scene is
not the simulator's is refused (`SCENE_MISMATCH`). The custody invariant covers the world's named parts, plus
"no part id twice" for parts created at run time.

**S3 belt frame.** The camera creates part tokens (`CAMERA_DETECT`); each keeps `pos0` at encoder `s0` and is
predicted as `pos0 + axis·(s_now − s0)`; later frames re-anchor it (association within 40 mm, same class). Unseen
for 0.8 s while in view → `stale`; predicted past the belt end → `MISSED` to the catch bin (verified by its sensor).
Allocation (`ALLOCATE`, by the net): on `s3_sort`, lane → arm, only while the intercept is still feasible, with the
target bin from the sort rule. On `cell:s3_sort`, to whichever arm is free now, reaches a bin the job's rule allows
and has the part in its window (from reach); `DEALLOCATE` puts a queued part back on the belt when its arm faults
or can no longer get there. Guard on `PICK_BELT`: verified, hand empty (`HANDS_FULL`), predicted in the arm's window
(`INTERCEPT_INFEASIBLE` past it, `NOT_YET` too far upstream). Interlock: the belt pauses from the cup's descent to
lift-off (`EVT_BELT_HOLD`) and stops with the cell on any suspend.

**S4 interlock and counting.** `B_DISPENSE` consumes A's arm token as well as B's: while B seals, nothing can move A.
`A_INDEX` and `A_PLACE_TRAY` claim zone P (B stays out while the tray turns or leaves). Four `SEAM` tokens (one per
side) must all be `SEAM_DONE` before `A_PLACE_TRAY` is enabled. Process watchdog during a seam: pressure ≥ 3 bar and
standoff 2–12 mm, else `EVT_PROCESS_PAUSE` / `PROCESS_PAUSE`: the seam returns to `SEAM_TODO` with `resume_from`
(its progress), A stays holding, B needs recovery; the next `DISPENSE` resumes there. Bead verified ≥ 85 % of the
path (`BEAD_NOT_VERIFIED`).

**Sensing depends on the fitted tool.** Pneumatic jaws give no width: grasp verified by RI[3] on and RI[2] off
(within 1 s), custody watched on RI[3] (and RI[2] staying off), release on RI[1]; grip force set by AO[1]. Servo jaws
(`jaws`, `combo`): width window and squeeze force as before. Suction and dispensing: pressure (and RI[4]/RI[8]).
The supervisor commands pneumatic jaws through RO[1]/RO[2] (the FANUC way) and counts the events they cause.

**Tools are capability tokens.** `TOOL@arm` holds the fitted tool (`{id, tool, jaws, cup, nozzle, home}`), `RACK@arm`
the parked ones; both are rebuilt from the tool-ID and slot sensors (authoritative: tools carry ID chips) on load,
recovery, resume, and whenever the sensors disagree with the ledger for 1 s. A skill that needs a capability reads it
(a read arc on `TOOL@arm` filtered on `jaws`/`cup`/`nozzle`), so the net only enables it with such a tool fitted; a
proposal may name the tool it wants (`"tool": "vacuum"`). `TOOL_CHANGE {params.tool}` (every recipe, every arm): hand
empty (`HANDS_FULL`), an empty rack slot for the fitted tool (`RACK_FULL`; it goes to the first empty one); a via point over the arm's own base keeps the
swing to the rack out of shared zones; verified by the tool-ID sensor (`TOOL_NOT_VERIFIED`). A failed skill gives back
the tool token it held. Invariant: no tool id in the ledger twice.

New rejection codes: `TOOL_NOT_FITTED`, `RACK_FULL`, `SCENE_MISMATCH`, `HANDS_FULL`, `INTERCEPT_INFEASIBLE`, `NOT_YET`, `TRACK_LOST`, `ALL_SIDES_DONE`.
New failure codes: `INTERCEPT_MISSED`, `INTERCEPT_TIMEOUT`, `PROCESS_PAUSE`, `PROCESS_PRESSURE_LOW`,
`BEAD_NOT_VERIFIED`, `NOZZLE_NOT_OUT`.

## 9b. The universal cell net and jobs (step 1; details in `CELL_NET.md`)

**The net.** The default net of every scene is `cell:<scene>`, generated from the world:
- reach (nominal IK);
- shared stations and their zones;
- parks outside every zone;
- each arm's tools and capabilities;
- process points and the conveyor.

A single-arm skill claims the zones its nominal path enters. Two-arm skills hold every shared zone from grasp to
release. The hand-written recipes stay loadable as job templates.

**The job.** A job is a goal, `POST /sup/goal {job}` or `{goal: {parts: {p: {to, via?, process?}}, order?, others?,
rules?}}`:
- `parts.p.to`: where the part ends up;
- `via`: stations it passes on the way, in order. Any arrival counts: a skill, reconciliation or an operator;
- `process`: steps done before it arrives. They become work-order tokens in the net;
- `order`: `[first, then]`;
- `others: keep` (the default): parts the job does not name stay where they are;
- `rules.sort`: for camera parts, by class.

A goal no sequence of skills can reach from the cell as it is is refused when set (`GOAL_UNREACHABLE`).

**The shield, with a job set,** adds these checks after the skill's own guards and before the dry run:

| code | when |
|---|---|
| `GOAL_NOT_IN_JOB` | the part is not in the job, and `others` is `keep` |
| `GOAL_ORDER` | the part waits for a part that is not done yet |
| `VIA_INCOMPLETE` | the part is brought to its target before its route is done |
| `PROCESS_INCOMPLETE` | the part is brought to its target before its process steps are done |
| `GOAL_PART_DONE` | a finished part is disturbed while no unfinished part needs its station |
| `GOAL_DEAD_END` | should the skill succeed, no sequence of the net's skills reaches the goal any more (search on a copy of the net: skills atomic, running ones finished, faulted arms recovered); for camera parts, a part put on a one-way station that the rule does not want it on |

**Feasibility.** One function serves the shield, the planner and the proof: `PAYLOAD_EXCEEDED` (more than 18 kg on
one arm) and `GRASP_INFEASIBLE` (jaws: width over 0.11 m; cup: over 6.1 kg or a handled part; two arms: a part shorter
than 0.8 m).

**Planner.** `GET /sup/plan` returns the shortest such sequence from the ledger. The goal-directed policy
(`demos.goal_run`, the page's Run job) follows it and re-plans after every change.

**Persistence.** The goal and its work orders (seams, with their progress) are saved with the ledger, so a restart
resumes the job.

**Events:** `EVT_GOAL_SET`, `EVT_GOAL_REACHED`, `EVT_GOAL_CLEARED`, `EVT_GOAL_DROPPED`, `EVT_ZONE_NARROWED` (a two-arm
zone lock whose other arm let go narrows to the arm still holding).

## 9c. Safety additions after the review (30 Nov) and skill registration

| what | behaviour | code |
|---|---|---|
| stale sensors | state or I/O image older than `STALE_S` (3 s for the simulator, whose gaps reach 1.5 s; `--stale-s`; the largest gap seen is `metrics.sensor_age_max_s`): new skills are refused `NO_SENSORS` (with the ages), the cell suspends `SENSORS_STALE`, and resume is refused until data is fresh | `core.STALE_S`, `adapter.age()/io_age()` |
| recovery during a suspend | every recovery command checks the mode; a suspend fails the recovery (`SUSPENDED_DURING_RECOVERY`, arms stay in FAULT); resume waits for a recovery in flight (`RECOVERY_STILL_STOPPING`) | `core._rcmd`, `core.recovering` |
| restart | on a restart from the saved ledger, an arm whose body is inside a zone gets that zone's lock and goes to FAULT (`EVT_RESTART_IN_ZONE`); recovery takes it to its park, then the watcher frees the zone | `core._restart_zones` |
| completion during a suspend | the skill completes, but the part it moved stays stale for resume to reconcile | `core._finish_ok` |
| the HTTP API | a foreign Host or Origin is refused (403), a POST body must be JSON (415), CORS only for local origins; not authentication | `server.make_handler` |

**Skill registration** (`GET /sup/skills`, `POST /sup/skills {spec} | {remove: name}`): a single-arm skill as data
(arm, from/to place, tool, steps with positions fixed or relative to the part or target). Refused with
`BAD_SKILL`, `NAME_TAKEN`, `OTHER_ARM`, `UNKNOWN_STEP`, `NOT_REACHED`, `NO_CAPABILITY`, `VERIFY_MISSING`,
`UNREACHABLE` or `PROOF_FAILED` (every job of the scene is re-proved with it). Accepted: stored per scene
(`supervisor/state/skills.json`), the net version changes, the cell net reloads over the cell as it is. The arcs are
the generator's, never the spec's. Details in `CELL_NET.md` §7.

## 10. Recipes in this version

| Recipe | Scenario | Zone |
|---|---|---|
| `s2_handover` | bar: table A → (A, suction over the centre of mass) → stand pair 2 → (B, jaws) → table B | `H`: x ±0.55, y −0.95…−0.15 |
| `s1_beam` | beam: stand pair 1 → both arms, soft follower → stand pair 2 | `S`: x ±0.75, y −0.9…0.9, z < 1.0 |
| `s3_sort` (scene s3_sort) | camera → belt-frame tokens → lane allocation → suction intercept → class bins | `C`: the belt, x ±0.3, z < 1.2 (shared) |
| `s4_seal` (scene s4_process) | tray: A picks, presents; B seals 4 edges, A indexes between; A places it out | `P`: B's process volume, x 0.1…0.5 |
| `cell:default` (generated, the default) | any job over the default cell: `s2`, `s1`, `s1s2`, `restore`, or a posted goal | `STAND1`, `STAND2`: over each shared stand, x ±0.55, y ±0.30 |
| `cell:s4_process` (generated) | job `seal` | `SEAL`: as `P` |
| `cell:s3_sort` (generated) | job `sort` (bins by class) | `C`: the belt |

Known limits of v0.2: parts are assumed level with yaw 0 in the plan; one suction cup per arm; the zone check samples
the TCP and wrist, not whole links (the simulator's own planner still refuses link collisions); telemetry is polled
(10 Hz page, 30 Hz state and I/O), not streamed.
