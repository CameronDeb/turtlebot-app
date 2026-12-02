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
  - `rate` is learned per 1.5 m square from the robot's own checks, pooled with the neighbouring squares at half
    weight, with a Gamma(2, 24 h) prior (about 1 move per object per day).
  - It is fitted on the proper likelihood. A check after `h` hours shows only whether the object moved *at least
    once*: `1 - e^(-r h)` if it moved, `e^(-r h)` if not. A "not found" is a mixture of moved, false positive
    (`p_false`) and detector miss (`p_miss` 0.1), weighed at the rate being fitted.
  - A change found within 1.5 m adds +0.15/h to the rate, fading over 3 h ("changes nearby").
  - If the robot itself drove up to the object for someone after it was last seen, `p_moved ≥ 0.6`. This is the
    robot's-own-actions term; set by Find, setting `REVISIT_TOUCH_ON_FIND`.
  - Two kinds of check are not evidence about the area: an object the robot handed over, and an entry already
    marked missing that turns up again.
- **Where moved things turn up.** An object first seen ≥ 1 h after the memory began counts as an *arrival*. Arrivals
  per square make the search prior.

- **Memory merging** (sim and `control/memory.py`). A sighting is the same object as a remembered one if they are
  within `max(0.5 m, 2.5 × combined position σ)`.
  - Position σ of one sighting = 5 cm + 6 % of the distance; it shrinks as views are fused (inverse-variance).
  - In the simulator, copies of one object that a sighting explains are folded together instead of being marked
    missing.

## Decisions (same robot actions for every policy)
- **Idle time** (`revisit` command, travel budget in metres). There are two kinds of action:
  - **check** a remembered object: go to a viewpoint 0.8–1.3 m away and take 3 pictures (±56°);
  - **look** all round from a search spot.
- **Request** (`find`): try remembered spots and look from places (here, then the search spots) in the order the
  policy gives; when the object is seen, approach it as before.

| Policy | Idle time | Request order |
|---|---|---|
| age | whatever was looked at longest ago | most recently seen first |
| quality | least well observed (views, viewing-angle spread, score; spots looked from least) | most reliable first |
| **ours** | most metres saved per metre driven (see below) | one queue: remembered spots (chance `p_valid`) and places to look all round from — *here* first, then search spots (chance = the rest, spread by where moved things turn up) — best chance per metre next |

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
  - Find: `_request_search`, the one-queue search.
- Tests:
  - `test_revisit.py`: policy maths and verify/revisit/find on the simulated robot.
  - `test_lab_walkthrough.py`: the whole loop inside the real lab floor plan. Opt-in: `LAB_WALKTHROUGH=1`.

## What the simulator iteration found (Dec 2)
1. **First version: wasted trips halved, but success flat.**
   - Idle checks could only confirm or rule out remembered spots; they never went looking.
   - Fix: added all-round looks from search spots as an idle action, for every policy.
2. **Ablation: per-area learning made things worse, so I debugged it.** Three bugs:
   - **(a) Re-sightings counted as "never moved".** An entry already marked missing that turned up again had the
     whole gap counted that way: about 100k false hours, against about 12k real object-hours.
   - **(b) Soft counts fed back on themselves.** A low rate made real moves look like detector misses, which kept
     the rate low.
   - **(c) Duplicate entries.** Far sightings (σ ≈ 0.25 m at 3.5 m) landed outside the fixed 0.5 m merge radius.
     The next look confirmed one copy and marked the other missing, so even rarely-changing shelves showed 30–50 %
     "not found".
   - After the fixes, learned rates rank the areas correctly, but busy desks are still underestimated about 3×:
     desk spots are close enough that a move to the next spot can look like "still there".
   - Fix (c) also helps every policy, because it is a memory bug. Baselines: wasted trips 0.70 → 0.40 per request.
3. **Hand-set skip threshold replaced by search theory.**
   - Remembered spots and search spots now go in one queue, best chance per metre first.
   - A week-old memory loses to looking around right here without any threshold.
4. **Honest finding: per-area learning is about neutral in the simulator.**
   - The gain over the baselines comes from putting reliability, time since seen and travel into one per-metre
     decision, plus the handed-over term.
   - The learning is kept because it doesn't hurt. Real lab data will show whether areas differ enough for it to
     matter.

## Final simulator results (Dec 2; 8 lab histories × 120 sessions; idle budget 10 m)
Paired differences on the same lab histories. Raw numbers are in `turtlebot-gs/results/revisit/sim_v3_*.json`.

**Request budget 12 m** (Find gives up after 12 m of driving):

| Lab | Success: ours / age / quality / no idle | m per request: ours / age | Total m per session: ours − age |
|---|---|---|---|
| structured | **0.85** / 0.81 / 0.79 / 0.78 | **4.5** / 5.3 (8/8) | −3.9 (8/8) |
| uniform | **0.84** / 0.80 / 0.80 / 0.80 | **4.6** / 5.4 (8/8) | −3.6 (8/8) |
| busy | **0.83** / 0.79 / 0.77 / 0.74 | **4.6** / 5.6 (8/8) | −3.9 (8/8) |
| static | 0.85 / **0.87** / 0.86 / 0.82 | **4.3** / 4.7 (7/8) | −1.8 (7/8) |
| structured, 0.25 m map drift | **0.78** / 0.66 / 0.61 / – | **5.2** / 6.2 (8/8) | −4.5 (8/8) |

**Request budget 25 m:** success is 0.93–0.95 for everyone (almost everything gets found eventually). Ours still
drives 1.1–1.2 m less per request and 3.8–4.5 m less per session than age-only and quality-only, except in the
static lab (−0.3 m per request, not significant).

**What to expect in the lab:**
1. **Clear win when things change and requests can't wander far.** About +4–6 points of success and ~1 m less
   driving per request. Wasted trips to stale spots are roughly halved: 0.23–0.25 vs 0.39–0.50 per request.
2. **In a room that barely changes, nothing to win.** Ours ties on success and saves a little driving. That's the
   expected sanity check.
3. **Robust to map misalignment.** At 0.25 m drift the gap grows to +12 points against age-only and +17 against
   quality-only, because ours treats doubtful entries as doubtful.
4. **Idle checks are not free.** Ours drives 3–5 m more per session than doing no idle checks, but fewer metres than
   the baselines' idle checks, and it gets more out of them.
5. **Per-area learning is neutral** (ours vs ours-no-learning within noise; slightly worse in the static lab, where
   learning can only add noise). Keep it, and measure on real checks.
