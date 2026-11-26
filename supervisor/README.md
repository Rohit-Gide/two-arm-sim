# Supervisor: safety and execution layer for two-arm-sim

A deterministic layer between a Physical AI (here: scripts standing in for one) and the two-arm cell:
**shield → coloured Petri net → per-arm FSM → simulator**, with a ground-truth auditor that scores how often the
ledger is wrong. Spec: [`docs/supervisor/CONTRACT.md`](../docs/supervisor/CONTRACT.md). Architecture rationale:
`../../dual_arm_fanuc_m_20i_sim_to_real_architecture (1).md`.

It uses only the simulator's standard `/api`. The one change outside this folder is an opt-in overlay hook in
`viewer/index.html` (`?overlay=<module url>`; nothing changes without it), proposed as a standard hook.

## Run

```
source ~/robotics_simulation/.venv/bin/activate
./run.sh                              # simulator, http://127.0.0.1:8700  (realistic errors, seed 1)
python -m supervisor.server           # supervisor, http://127.0.0.1:8800  <- open this page
python -m supervisor.demos all        # or: s2 | s1 | faults | f_weak_grip | ...  (also buttons on the page)
python -m supervisor.analysis         # offline proof of both recipes
```

The page shows the simulator's 3D view with the overlay (zones coloured by lock owner, the ledger's belief of each
part as a ghost box, FSM state per arm, supervisor mode), the live Petri net, both FSMs, every shield decision with
its reason code, events, virtual I/O, and the auditor's tiles. It has buttons for scenarios, fault injection,
recovery and the offline check.

## Files

| file | what |
|---|---|
| `petri.py` | coloured Petri net: typed tokens, variable binding, atomic firing, trace, invariants; offline reachability with inhibitor arcs |
| `fsm.py` | the arm FSM (9 states, allowed transitions enforced) |
| `adapter.py` | the only code that talks to the sim: sensor view vs ground truth, bypass and event-gap detection; virtual presence sensors |
| `kin.py` | nominal kinematics for the shield's reach and zone dry-run |
| `skills.py` | skill_id → step list (APPROACH / ACTION / VERIFY / RETREAT), dry-run, executor with custody watchdog and multi-sensor verification |
| `recipes.py` | S2 hand-over and S1 beam carry as Petri-net recipes; re-entry variants |
| `core.py` | the supervisor: shield, runs, failure → FAULT, recovery, reconciliation, suspend/resume, zone watcher, auditor |
| `analysis.py` | offline check: every reachable state, failures included, for invariant violations and traps |
| `server.py` | `/sup` API, live page, overlay, scenario runner, fault injection |
| `demos.py` | the scripted "AI": 2 nominal + 6 fault scenarios |
| `web/` | live page and 3D overlay |

## Results (26 Nov 2026, realistic-error world seed 1, real time)

| scenario | outcome | what it shows |
|---|---|---|
| `s2` | 5 skills ok; 6 bad proposals refused (`NOT_ENABLED`, `UNREACHABLE`, 3 × `ZONE_NOT_HELD`, `ARM_NOT_READY`) | B queued in `WAIT_PERMIT` starts by itself when A leaves zone H |
| `s1` | 3 coupled skills ok | both FSMs in lockstep; soft follower; zone S held by the pair |
| `f_weak_grip` | `CUSTODY_LOST` on the test lift; recovery re-finds the bar; retry ok | a real loss caught (auditor: 1 caught, 0 silent) |
| `f_bypass` | direct sim command → `EVT_BYPASS` → stop, suspend, tokens stale → resume reconciles → finished | no command outside the supervisor goes unnoticed |
| `f_stiff_carry` | `collision_detect` mid-carry → recovery sees both still holding → `HELD@ab` → soft retry ok | recovery without guessing |
| `f_event_gap` | 3 lost events detected → suspend → reconcile → finished | the ledger never runs on missed events |
| `f_stuck_sensor` | place not verifiable → part `unverified` → operator confirms → finished | auditor counts 1 false reject (honest cost of a bad sensor) |
| `f_zone_conflict` | move into a held zone refused while the other arm works | zone mutex at proposal time |

Over all 8 scenarios: 0 ledger desyncs against ground truth, 0 invariant violations, 0 illegal FSM transitions.
Offline: both recipes proved free of invariant violations and traps over every reachable state (S2: 160, S1: 67),
failures and recoveries included. The first version of S2 was **not**: the analysis found a recovery deadlock (an arm
faulting inside a zone while holding the part keeps the lock and could never finish), fixed by re-entry transitions.

Timing, measured: firing or refusing a transition costs ~0.02–0.1 ms; a full shield decision with the kinematic
dry-run is 2–50 ms (Python). End-to-end reaction is bounded by HTTP polling (state at 30 Hz). The document's
"< 0.5 ms" holds for the net, not for the loop.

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
- Station presence sensors are virtual (derived from sim truth through a delay); the sim has no conveyor, camera
  or vacuum EOAT yet, so S3/S4 are not modelled.
- Telemetry is polled, not streamed. Unit tests for `petri.py`, `fsm.py`, `adapter.py` are still to write.
