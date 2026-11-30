# The supervisor on two-arm-sim: what it is, how to try it, where it is going

Branch `dhawan`. For peers reviewing the branch: what this layer does, why it exists, how to run it, what it does
today and what it does not, and the next steps. The design detail is in `docs/supervisor/` (links in section 10).

## 1. Why: deterministic execution under a Physical AI

A Physical AI (a VLA or world-action model, through an orchestrator) is good at deciding *what* to do next in an
unstructured cell. It is stochastic, runs at 20 to 100+ ms, and gives no guarantee against two arms entering the same
space, a part being dropped and forgotten, or a cell that deadlocks. Static PLC logic gives those guarantees but does
not generalise across parts and tasks.

The architecture combines the two: the AI **proposes** skills; a deterministic layer **decides** whether each may run
now, **executes** it through a fixed lifecycle, **verifies** the result against sensors, and keeps a **ledger** of what
is where. The AI reads that ledger as its memory of the cell, and replans around the layer's refusals, which come with
reason codes. This is a runtime safety shield (Simplex style) around a learned policy, with supervisory control
(Ramadge-Wonham, coloured Petri nets) for the cell and an ISA-88 / PackML style state machine for each arm.

```
  PHYSICAL AI / ORCHESTRATOR (GIDE)        proposes skills, sets jobs, reads the ledger
            │  propose(skill, arm, station, part)  ▲ accept | refuse(reason code) | state, plan
            ▼                                       │
  SUPERVISOR (this branch: supervisor/)
    shield ......... legal now? (net, guards, zones by dry run, tools, job guards, dead-end look-ahead)
    Petri net ...... the ledger: typed tokens for parts, arms, zones, stations, tools, seams
    arm FSMs ....... IDLE → APPROACH → ACTION → VERIFY → RETREAT → (PAUSED) → FAULT → RECOVERY
    watchers ....... custody, bypass, lost events, stale sensors, zone release, reconciliation, suspend/resume
            │  standard robot API (the bridge; on a real cell, the vendor drivers)
            ▼
  ROBOTS + CELL I/O (here: the two-arm simulator, twoarm/)       hard safety stays in the robot's DCS / safety PLC
```

The software layer decides deterministically (the same ledger and proposal always give the same verdict) and keeps
custody. It is **not** a certified safety function: life safety stays with the controller's DCS and the safety PLC,
whose zones should enclose this layer's zones.

## 2. What this merge explains

1. **The cell first, then the job.** The supervisor reads the cell and works out the rules: who reaches what, which
   zones are shared, where the parks are, what each tool can do, who can hold and who can process. From that it
   generates one net of everything that is **legal** in the cell (the universal cell net).
2. **A job is a goal, not a script.** We say where each part must end up, through which stations, after which
   process steps and in which order. The planner finds the steps; the shield refuses anything that breaks the job
   or leads to a dead end.
3. **The architecture stays fixed; the registry grows.** New skills are registered as data, checked, and every job
   is re-proved before the skill can run. Nothing new is hard-coded into the net.
4. **The tokens always match the real cell.** Every result is verified against sensors before the ledger moves.
   Lost parts, bypasses, lost events and stale sensor data are caught, and the cell suspends, reconciles from the
   sensors and recovers.
5. **Proven, not only tested.** For every job, every reachable state is checked offline, including failures and
   recovery: zone exclusion, custody, station capacity and no trap.

## 3. The cell and the four scenarios

Two FANUC M-20i style arms (20 kg payload) face each other across a shared middle. The simulator (`twoarm/`, MuJoCo)
models joints, payloads, grippers and a suction cup, presence sensors with delay and noise, valve lag, tool racks and
FANUC-style I/O signals, a conveyor with a camera, and a seam dispenser. The scenarios come from the architecture
document's benchmark cases:

| scene | scenario | what makes it hard |
|---|---|---|
| `default` | S1: two-arm beam carry (20.7 kg, too heavy for one arm) | both arms on one part: the zones and the custody are shared |
| `default` | S2: hand-over at a stand (no arm reaches both tables) | a deadlock-free hand-over through a shared zone |
| `s3_sort` | S3: parallel pick-and-sort from a moving belt | parts known only from a camera, a shared belt zone, timing |
| `s4_process` | S4: one arm holds a tray, the other seals its four edges | an interlock: the holder may not move while the processor works |

Fault cases: weak grip, vacuum leak, someone driving an arm past the supervisor, a motor tripping in a stiff two-arm
carry, lost controller events, a stuck presence sensor, a zone conflict, a belt rush, and a pressure drop mid-seam.

## 4. What it does today

**Two ways to describe a job**
1. **Hand-written recipes** (`supervisor/recipes/`): a Petri net per scenario, as a sequence: "table A → stand 2 →
   table B". Small, readable, proven. They stay as templates.
2. **The universal cell net** (`supervisor/cell/cellnet.py`): the net of everything *legal* in a cell, generated from the
   cell itself. The generator works out:
   - which stations each arm reaches (nominal inverse kinematics), which are shared, the zones over them, and parks
     outside every zone;
   - each arm's tools and so its capabilities (jaws, cup, nozzle);
   - who may hold and who may process at a process point (S4);
   - each arm's pick window on the belt (S3).

   It then generates pick and place for each arm and station, two-arm grasp, carry and release where both arms
   reach, the process and belt skills, and tool changes. The S2 hand-over is written nowhere: it follows from the
   fact that no arm reaches both tables.

**Jobs as goals** (`supervisor/cell/goals.py`): a job says where parts must end up, through which stations, after which
process steps, in which order (`{"parts": {"bar": {"to": "table_b", "via": ["stand_2"]}}, "order": [...]}`), or, for
parts from a camera, which bins each class may go to. Any planner may then propose any sequence. The shield refuses:
- what breaks the job: a part outside the job, the wrong order, a route not followed, a process not finished;
- a move after which the job can no longer be finished (`GOAL_DEAD_END`, a breadth-first look-ahead);
- a goal that cannot be reached from the cell as it is (`GOAL_UNREACHABLE`).

A planner (`GET /sup/plan`) returns the shortest legal sequence, and a goal-directed policy follows it and re-plans
after every failure.

**Proofs** (`supervisor/analysis.py`): for each recipe and each job, every reachable state is explored, including
failures, recoveries and reconciliation. In every state: zone mutual exclusion, one owner per arm, custody of each part,
station capacity; and no trap (no state from which the job can no longer be finished). All pass (72 to 61 232 states per job).

**Skill registration** (`supervisor/cell/registry.py`, `POST /sup/skills`): a new skill (a new path, under another name,
for a move the cell already allows) is submitted as data. It is refused with a reason code if:
- it is not reached or the arm cannot have its tool;
- it drives the other arm;
- it does not verify its result (presence, release, grasp, vacuum, weight);
- its path is unreachable;
- any job of the scene no longer proves with it.

When it passes, the supervisor computes the zones its path sweeps, builds the net arcs itself (so a registered skill
cannot express an illegal move), stores the skill, and reloads the net over the cell as it is. The net is versioned.

**Execution and recovery**: every skill runs through the arm FSM and its steps are checked against zones while they
run. Its result is verified against sensors (grasp stroke, weight, vacuum, presence) before the ledger moves. The
supervisor then:
- detects a part lost in transit;
- suspends on a bypass, on lost events or on stale sensor data;
- reconciles the ledger from the sensors before it resumes;
- recovers faulted arms to their parks.

## 5. Try it

Requirements: Python 3.10+, the repository's `requirements.txt` (MuJoCo, numpy). From a clone:

```bash
git clone https://github.com/Rohit-Gide/two-arm-sim && cd two-arm-sim && git checkout dhawan
python -m venv .venv && . .venv/bin/activate && pip install -r requirements.txt
python -m pytest tests -q                       # 190 offline tests: simulator, shield, HTTP guard, cell net, goals, registration, proofs
python -m supervisor.analysis                   # the proofs (about 2 minutes)
python -m supervisor.cell.cellnet default       # what the generator derived for a cell, and the net it made
```

Live (two terminals; pick a scene):

```bash
./run.sh                                        # the simulator and its viewer: http://127.0.0.1:8700
                                                #   (./run.sh --scene s3_sort | s4_process for the other cells)
python3 -m supervisor.server                    # the supervisor and its page: http://127.0.0.1:8800
```

On the supervisor page, choose a job in the Job card (`s2`, `s1`, `s1s2`, `restore`; `seal` in s4_process; `sort`
in s3_sort), press **Plan** to see the sequence, and **Run job** to have the scripted policy carry it out. The net,
the ledger, the FSMs and every decision update live, and the simulator's viewer shows zones, tokens and the fitted
tools. Scenario scripts, including the fault cases:

```bash
python -m supervisor.demos s2                   # one scenario; `all`, `cell_all`, `cell_s3_all`, `cell_s4_all` for groups
```

The scripts stand in for the Physical AI: they only propose, through the same API a planner would use (`GET /sup` lists
it). `supervisor/README.md` has the full command list and results.

## 6. What it does not do yet

- **Real time.** Python over HTTP polling at 30 Hz: a decision takes a few milliseconds, and the look-ahead can add
  tens of milliseconds and has no time budget yet. Production needs an in-process library or low-latency IPC, and a
  bounded look-ahead.
- **Safety certification.** Nothing here is SIL or PL rated. It must sit inside the controller's DCS zones and a
  safety PLC.
- **Real perception.** Part poses come from the simulator's sensors and a simulated camera, with noise but without
  the uncertainty of a real model.
- **Other robots.** One arm model, through one adapter (`supervisor/execution/adapter.py`). A vendor bridge is a second adapter
  with the same contract.
- **Authentication.** The API accepts only local pages and hosts, but has no authentication. On a real cell the
  drivers must accept commands only from the supervisor's host.
- **Registration scope.** Single-arm pick and place skills only; two-arm and process skills are next.

**Known open issues** (from the pre-merge review; not fixed yet, so you do not need to report them):
1. After a benign belt-pick failure, the arm's FSM goes to FAULT while the net returns it READY. The belt zone stays
   locked until an operator recovers the arm.
2. The dead-end look-ahead searches under the supervisor's lock, limited only by its state count. A large search
   could stall the 20 Hz watches. Cut-off results are not cached.
3. Conveyor commands are not checked against the mode or a belt hold.
4. Bypass detection can be fooled by expectation credits left after a timed-out command, and an analog output
   write logs no event.
5. An invariant violation at the moment a skill starts suspends the cell but still returns ok. A completion that is
   not enabled leaves its run stuck.
6. Operator confirm accepts any place in any mode.
7. `/sup/inject` (fault injection) is always on. It should sit behind a startup flag that a real cell never sets.
8. Small cleanups: a misplaced docstring, unused variables, hand-built net clones, repeated constants.

## 7. Where this fits in GIDE

GIDE's Physical AI and orchestrator decide what to do across many robot brands. This layer is the cell's **permission
and custody service** between them and the robot bridge. It answers at every skill boundary: may this start now, where
is everything, did it really happen. It gives the AI:
- a structured memory of the cell;
- refusals it can replan around;
- feasibility and plan queries before it commits;
- labelled outcomes (every verify guard passes or fails) as data to improve skills from.

The architecture stays fixed while the **registry** grows: new skills, objects and processes are registered and
proved, not coded into the net. That is the path from this simulator to many cells and robot types.

## 8. Status against the plan (the architecture document's "move ahead" steps)

| step | status |
|---|---|
| 1-2 research and architecture | done (the architecture document) |
| 3 simulation fine-tuning (sensors, delays, noise, scenes S1-S4, tools, signals, visuals) | done |
| 4-6 demonstration scripts through the FSM lifecycle, integrated with the supervisor | done |
| 7 edge cases and failure modes, run against the supervisor | done (9 fault cases, proofs per job) |
| beyond the plan: the universal cell net, jobs as goals, skill registration | done |
| 8 other robot types in simulation | next |
| 9 real hardware | later |
| 10-11 the gate on any robot and process, the registry growing for GIDE's orchestrators | the direction |

## 9. Next steps

1. Bound the look-ahead by time and run it outside the supervisor's lock. Settle whether a cut-off search refuses or
   allows the move.
2. Extend registration to two-arm and process skills, and register skills as templates bound to stations at load.
   That is what fleet-shared skills need.
3. A recovery advisor: precomputed recovery sequences from the proofs, offered to the orchestrator after a failure.
   Every step still goes through the shield.
4. A second robot model and a second adapter, to test transfer across embodiments.
5. A trace export of every decision with its evidence (labelled data for skill refinement), and a side-by-side
   timing of the same motions with and without the supervisor.
6. A low-latency deployment form: the supervisor as a library, or behind IPC, next to the bridge.

Later scope, already decided:
- live fault injection during a run, with a recovery manager;
- a fault-campaign runner;
- a configuration-flip guard (an arm changing its IK configuration mid-path);
- FANUC CAD meshes in the viewer;
- a Rust port of the shield and the net, after development;
- the GIDE interface;
- real perception.

## 10. Where to read next (in this order)

| # | file | what |
|---|---|---|
| 1 | `docs/supervisor/CONTRACT.md` | the contract between the AI, the supervisor and the cell: endpoints, reason codes, tokens, the 7-state FSM, guards, recovery, integrity monitors |
| 2 | `docs/EXTENSIONS.md` | what was added to the simulator for it: sensors with delay and noise, suction, tools and tool change, FANUC-style I/O, the S3 belt and camera, the S4 dispenser |
| 3 | `docs/supervisor/CELL_NET.md` | the universal cell net, goals, the planner and look-ahead, the proofs, skill registration |
| | `supervisor/README.md` | commands, files, results tables |
| | `supervisor/core.py` | the supervisor itself |
