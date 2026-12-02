# Revisit policy (branch `revisit-staleness`, Dec 2, 2026)

The second half of the revisit score (staleness) plus the decisions it drives, at **object level** on the robot's
object memory. The map-level reliability planner (`turtlebot-gs/tools/revisit_planner.py`) is unchanged.

## Model (control/revisit.py)
For each remembered object: `p_valid = (1 - p_false) * (1 - p_moved)`.

- **Reliability, `p_false`.** This is the chance the entry is a detector false positive.
  - Formula: `clip(1.5 - 2.2*best_score, 0.03, 0.7) ^ min(views, 3)`, times 0.7 if it has been seen from directions
    ≥ 40° apart.
  - Calibrated on the lab's real detections: wrong entries scored 0.40–0.56; real ones mostly 0.55–0.82.
- **Staleness, `p_moved`.** Formula: `1 - exp(-rate(x, y) * hours since last seen)`, where:
  - `rate` is learned per 1.5 m square from the robot's own checks (Gamma–Poisson: moves / hours of exposure,
    pooled with the neighbouring squares at half weight). The prior is 1 move per object per 24 h.
  - A change found within 1.5 m adds +0.15/h to the rate, fading over 3 h ("changes nearby").
  - If the robot itself drove up to the object for someone after it was last seen, `p_moved ≥ 0.6`. This is the
    robot's-own-actions term; set by Find, setting `REVISIT_TOUCH_ON_FIND`.
  - When a check doesn't find the object, the miss is split between "moved", "never there" and "detector missed
    it", in proportion to their probabilities. That stops phantoms from making an area look busy.
- **Where moved things turn up.** An object first seen ≥ 1 h after the memory began counts as an *arrival*. Arrivals
  per square make the search prior.

## Decisions (same robot actions for every policy)
- **Idle time** (`revisit` command, travel budget in metres). There are two kinds of action:
  - **check** a remembered object: go to a viewpoint 0.8–1.3 m away and take 3 pictures (±56°);
  - **look** all round from a search spot.
- **Request** (`find`):
  1. try remembered spots;
  2. then look all round from where it is;
  3. then look from search spots.

| Policy | Idle time | Request order |
|---|---|---|
| age | whatever was looked at longest ago | most recently seen first |
| quality | least well observed (views, viewing-angle spread, score; spots looked from least) | most reliable first |
| **ours** | most metres saved per metre driven (see below) | `p_valid` per metre, greedy; skip spots with `p_valid < 0.12`; search where things have turned up, per metre |

How "ours" values the two idle actions:
- **check:** demand × (1 − `p_valid`) × trip length;
- **look:** demand × P(whereabouts unknown) × share of arrivals near the spot × 10 m.

Demand = how often each label has been asked for in Find requests (+1).

Search spots on the robot = farthest-point samples of where the robot stood when it saw things, plus the dock.
Travel on the robot = straight line × 1.3 (no global planner on the PC yet).

## Code
- `control/revisit.py`: the model and policies (plain Python, shared by the simulator and the robot).
- `control/revisit_sim.py` + `manage.py revisit_experiment`: the lab simulator.
  - Real floor plan: run_06 lidar map, 0.25 m roadmap with 0.2 m clearance.
  - Four areas with different move rates.
  - People take fetched things and put them back elsewhere.
  - Detector calibrated on the lab's archive.
- `control/revisit_app.py`: links the policy to the database. It builds beliefs from `ObjectMemory`, the change
  model from `MemoryCheck` history, demand from Find jobs, and search spots.
- `control/executor.py`:
  - `_navigate`: planned legs with the stall, obstacle and no-go guards;
  - `_check_entry`;
  - `do_verify` ("check the mug", the Check button);
  - `do_revisit` ("revisit" / "check the room", the Revisit button);
  - Find: memory first, then look round, then search spots.
- Tests:
  - `test_revisit.py`: policy maths and verify/revisit/find on the simulated robot.
  - `test_lab_walkthrough.py`: the whole loop inside the real lab floor plan. Opt-in: `LAB_WALKTHROUGH=1`.
