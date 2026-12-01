# The universal cell net and jobs as goals (step 1)

A hand-written recipe (`supervisor/recipes/`) mixes two things:

- **legality**: zones, custody, station capacity, tools, interlocks. These are true for any job in this cell.
- **one job's sequence**: S2 is "table A → stand 2 → table B", and B may only pick at stand 2. That is true for one job.

The cell net separates them:

| layer | where | what it says |
|---|---|---|
| world analysis | `cellnet.CellModel` | which stations each arm reaches; which are shared; the zones; the parks; each arm's tools and capabilities; process points; the conveyor |
| legality net | `cellnet.generate(scene)` → recipe `cell:<scene>` | every skill that is legal somewhere in the cell, as Petri-net transitions over typed tokens |
| job | `goals.Goal` (`POST /sup/goal`) | where the job's parts must end up, through which stations, after which process steps, and in which order |
| shield | `core._start` | legal now (net, guards, dry run)? breaks the job (job guards)? still finishable afterwards (dead-end look-ahead)? |
| planner | `goals.Planner` (`GET /sup/plan`) | the shortest sequence of skills from the ledger to the goal: the same search the look-ahead uses |

The hand-written recipes stay as proven job templates. Every one of their transitions has a generated counterpart
(`python -m supervisor.cell.cellnet` prints the comparison, and a test checks it).

## 1. World analysis

The world analysis uses nominal kinematics only, as on a real cell (`execution/kin.py`, the controller's model).

- **Reach.** An arm reaches a station if IK exists, tool down, at the grasp height (top + 0.03 m) and at the transit
  height (1.10 m). For a bin, the check is at its drop height. In the default cell, table A is A's only, table B is
  B's only, and both stands are shared. The S2 hand-over follows from this geometry: no recipe has to say it.
- **Zones.** There is one zone over each shared station: x ± 0.55 (the widest grasp offset there, two-arm grasps at
  ± 0.45, plus 0.10), y ± 0.30, from the floor to 1.60 m.
  - A process point's zone is the space between the presented part and the processing arm. For S4 this gives
    x 0.1…0.5, y ± 0.4, z 0.9…1.35, the same as the hand-written zone P.
  - The conveyor declares its shared stretch (zone `C`).
  - A cell may override any zone (`W.extra["zones"]`).
- **Parks.** The scene's park is kept if it is outside every zone and the arm can get there from its joint home
  without entering one. Otherwise the park moves over the arm's base, where the tool change's via point is.
  - In the default cell, A's given park (−0.45, 0.35) lies inside STAND1, and from home, B's given park is reached
    through STAND2. Both are derived: (∓0.70, 0, 1.15).
- **Process points: who holds, who processes.** A process point gives only where it is, its tool (`nozzle`), its
  number of sides and the parts it accepts. Every (holder, processor) pair the world allows is derived:
  - a holder reaches the point tool-down and can grip an accepted part with a tool it can have;
  - a processor is another arm that can have the process tool and reaches the edge facing it.

  In S4 that gives A holds and B seals (A has no nozzle; `python -m supervisor.cell.cellnet s4_process` prints why each
  role is or is not possible). A scene may restrict the roles (`holder=` / `processor=`), as an override.
- **The belt (S3).** Each arm's intercept window is the longest stretch of the belt where its cup reaches both lanes
  at the contact and hover heights of every part class, less 5 cm, inside the camera's view: −0.825…0.825 m for both
  arms (the scene's hand-tuned windows were −0.55…0.65). The arms wait at their parks, outside the belt zone.
- **Claimed zones.** A single-arm skill claims exactly the zones its nominal path enters, computed by the dry run from
  the arm's park. For example, `B_PLACE_stand_1` claims STAND1 and STAND2, because B's swing from its park crosses
  stand 2. Every generated skill starts by moving to its arm's park, so the path the shield checks at run time is the
  one the zones were computed from.
- **Two-arm skills** hold every shared zone from the grasp to the release; both arms are committed to the part anyway.

## 2. The generated net

For each arm, each station it reaches, and each capability its tools can give it:

| skill | arms | from → to | guard (shield) |
|---|---|---|---|
| `PICK` jaws / cup | one | `PART@s` → `HELD@arm` | grasp feasible for this part (mass ≤ 18 kg; jaws: width ≤ 0.11 m; cup: mass ≤ 6.1 kg, no handle), hands empty |
| `PLACE` | one | `HELD@arm` → `PART@s` (a bin: place only) | station free (sensor agrees) |
| `SYNC_GRASP` | both, jaws | `PART@s` → `HELD@ab@s` (s stays reserved) | part ≥ 0.8 m long, hands empty |
| `SYNC_CARRY` | both | `HELD@ab@s` (or `HELD@ab`, after a recovery) → `HELD@ab@t` | t free |
| `SYNC_RELEASE` | both | `HELD@ab@t` → `PART@t` | |
| `PRESENT` / `DISPENSE` / `INDEX` / `PLACE` from the process point | each derived (holder, processor) pair | `HELD@h` → `PRESENTED`; seams `SEAM_TODO` → `SEAM_DONE` | the part is processable there; the holder is interlocked during a seam; the turn between sides is 360°/sides |
| `PICK_BELT` | one, cup | `QUEUE@arm` → `HELD@arm` | the S3 intercept guards (camera tracking, the window from reach); on the cell net it starts only once the part is in reach, so an arm never waits inside the belt zone |
| `TOOL_CHANGE`, `HOME`, `MOVE_TO` | one | | as before |

Every skill that claims a zone also gets a re-entry variant, as the hand-written recipes do. The default cell gets
32 skills and 2 zones, S4 gets 15 skills, and S3 gets 12.

Feasibility lives in one pure function (`cellnet.grasp_ok`), used by the shield, the planner and the proof alike:
`PAYLOAD_EXCEEDED`, `GRASP_INFEASIBLE`.

With more than one possible pair, the skills are named per pair (`B_DISPENSE_FOR_A`, `A_DISPENSE_FOR_B`, one
zone per processor) and the PRESENTED part records its holder. The planner chooses: in a variant of S4 where A can
also fit the nozzle, both ways are generated, and the plan still has A hold, because B reaches no table the tray
can come from (a test checks it).

**Belt allocation (S3).** The camera's parts are allocated by the cell net's own scheduler (`cellnet.belt_allocate`),
not by lane:
- a part goes to an arm that is free now (idle, hands empty, nothing queued), that reaches a bin the job's rule
  allows for its class, and that will still have the part in its window; the nearer arm of those, the most
  downstream part first. Its target bin is the first such bin of the rule;
- a queued part whose arm faulted, or that will be past the arm's window before it can get there, goes back on
  the belt (`DEALLOCATE`), for the other arm or the catch bin.

So when A is busy, the next part on A's side goes to B, and a rule such as "boxes only into bin B1" sends every box
to B. The hand-written `s3_sort` keeps its lanes and its fixed bins, as a template.

## 3. Jobs as goals

```json
{"name": "s1s2",
 "parts": {"bar":  {"to": "table_b", "via": ["stand_2"]},
           "beam": {"to": "stand_2"},
           "tray": {"to": "table_out", "process": ["seal"]}},
 "order": [["bar", "beam"]],
 "others": "keep",
 "rules": {"sort": {"box": ["bin_a1", "bin_b1"], "flat": ["bin_a2", "bin_b2"]}}}
```

| field | meaning | enforced by |
|---|---|---|
| `parts.p.to` | where part p must end up | goal test |
| `parts.p.via` | stations it must pass, in this order. Any arrival counts: a skill, the reconciler or an operator | `VIA_INCOMPLETE`: p brought to `to` before its route is done |
| `parts.p.process` | process steps done before it arrives. Each becomes work orders in the net (one `SEAM_TODO` per side) | `PROCESS_INCOMPLETE` |
| `order` | `[first, then]`: `then` is not moved until `first` is done | `GOAL_ORDER` |
| `others` | `keep` (the default): parts the job does not name stay where they are; `free` lifts this | `GOAL_NOT_IN_JOB` |
| finished parts | a finished part stays where it is, unless an unfinished part still needs its station (a failure can leave it there too early) | `GOAL_PART_DONE` |
| `rules.sort` | for parts that come from a camera: the bins each class may go to. Refused when set if no arm that picks from the belt reaches any of a class's bins | the allocator (which arm, which bin); dead-end look-ahead (a bin is one-way) |

Jobs of each scene are in `goals.JOBS`:
- default: `s2`, `s1`, `s1s2`, `restore`;
- s4_process: `seal`;
- s3_sort: `sort`.

Any other goal can be posted as JSON. A goal that no sequence of skills can reach from the cell as it is is refused
when set (`GOAL_UNREACHABLE`).

## 4. Dead-end look-ahead and the planner

Both work on a copy of the net:
- every skill is atomic and succeeds;
- running skills are assumed to finish;
- faulted arms are assumed recovered;
- zone locks of empty hands are released, as the zone watcher would.

The search fires the net's own transitions, with the same arcs, bindings, updates and static guards (feasibility,
hands, the job guards). The state is the marking, with part identity, side, route progress, seams and tool types.

- **Look-ahead (shield):** fire the proposal, then search breadth-first for any sequence that reaches the goal. If
  none exists, the proposal is refused with `GOAL_DEAD_END`. If the goal is already out of reach, or unknowable
  (an unverified part, which an operator must place), one more move is not refused.
  - For camera parts the look-ahead is per part: a part put where no skill takes a part from again, and where the rule
    does not want it, is a dead end.
  - In the default cell every move can be undone, so the dead ends that matter there are prevented by the job guards;
    the look-ahead is the general safety net.
- **Planner (`GET /sup/plan`):** the shortest such sequence, as proposals (`transition, skill, arms, station, part,
  tool`). It takes 0.2–40 ms for the jobs here; the "detour" job (route stand 2 then stand 1, the beam to end on stand
  1) takes 14 steps and 194 states.

## 5. The goal-directed policy

`demos.goal_run` stands in for the WAM:
- **Ask:** get the plan from the ledger.
- **Propose:** every step it can start now. A step's arms must be idle, its part must not be in a running skill, and
  no earlier step may need that arm or part.
- **Recover:** an arm in FAULT is recovered, as an operator would, and the policy plans again.
- **Stop and report** when the shield refuses a planned step twice, or when no plan exists (an operator decides).

The page's **Run job** button runs it on whatever job is set.

## 6. Proofs per job

`python -m supervisor.analysis` proves the hand-written recipes as before, plus `cell:<scene>#<job>` for every job.

**What is unfolded:**
- each named part (places `PART@s|bar`, `HELD@ab@s|beam`, …);
- each tool by its capability class (`TOOL@a|jaws`, `TOOL@b|jaws+cup`): the net only ever reads capabilities, so
  tools with the same ones are one class;
- route progress (`VK|bar`) and seams per part.

**What is modelled:**
- the job guards and the feasibility guard, as guards on transitions;
- the supervisor's own moves: recovery, the zone watcher (release, and narrowing a two-arm lock to the arm still
  holding), reconciliation (onto a station, into one hand, or into both only with jaws on both arms; never onto a
  station a running skill takes its part from), and restoring station tokens;
- **the look-ahead:** a skill start whose success leads to a state that cannot reach the goal is refused; failures,
  reconciliation and recovery are never refused. This is computed as a fixpoint.

**What is checked:**
- in every reachable state: zone mutex, arm exclusivity, custody per part, station capacity;
- no trap: no state from which the job can no longer be finished. The exception is a part where no skill that can
  take it starts from (the beam fallen onto a table only one arm reaches); that is reported as out of the net's
  hands, an operator's job.

| job | states | result |
|---|---|---|
| `cell:default#s2` | 16 968 | proved |
| `cell:default#s1` | 44 528 | proved |
| `cell:default#s1s2` | 61 016 | proved |
| `cell:default#restore` | 72 | proved |
| `cell:s4_process#seal` | 6 216 | proved |
| `cell:s3_sort#sort` | 2 260 (uncoloured, as `s3_sort`) | proved |

**What the proofs found on the way, now fixed:**
- **Reconciliation could put a stale part onto a station while a running skill was taking another part from it.**
  That breaks capacity when the pick completes. The real reconciler now counts that station as explained.
- **A two-arm zone lock could strand a part.** After a failed carry where only one arm still holds the part, the lock
  stayed with both arms forever. The zone watcher now narrows the lock to the arm still holding
  (`EVT_ZONE_NARROWED`), so that arm's re-entry place can finish.
- **"A finished part stays" was too strong.** A failed carry can leave the beam finished on stand 2 before the bar
  has passed through it. A finished part may now move while another part still needs its station.
- **A job that leaves other parts free to move has a very large state space.** S1+S2 with no order and every part
  free was cut off at 400 000 states. This is why `others: keep` is the default: a job owns its parts.

## 7. Skill registration (`supervisor/cell/registry.py`)

The net grows by registration, not by fusing nets at runtime. A skill learned or written elsewhere is submitted as data
(`POST /sup/skills {spec}`; the spec format is in the module's docstring): one arm, where its part comes from and goes
(`HELD@arm` / `PART@station`), the capability a pick needs, and its steps. Positions are fixed, or relative to the part
or the destination.

Checks, in order:
1. the spec: name, places, step kinds, and every step drives only this arm;
2. reach and capability, from the cell model;
3. verification: a place must verify the release and the station's presence; a pick must verify the grasp or vacuum
   and the weight;
4. the dry run of its path from the arm's park, for every part it can carry: its zone claims;
5. every job of the scene re-proved with it.

Only then is it stored and the net version changes; the cell net reloads over the cell as it is. The arcs (custody,
station capacity, zone locks) are built by the generator, so a registered skill can only add a new **path** for a
move the cell already allows, never an illegal move. Removing a skill re-proves the jobs too (a job may rely on it).

Example: `A_PLACE_TABLE_A_HIGH`, a place on table A with a higher approach. The four default jobs re-prove in about
50 s (17 544 / 44 744 / 63 344 / 72 states). `B` placing on table A is refused `NOT_REACHED`; a place without
`verify_presence` is refused `VERIFY_MISSING`.

Next: two-arm and process skills, skills as templates bound to stations at load (fleet sharing), and proving only the
jobs a new skill can affect.

