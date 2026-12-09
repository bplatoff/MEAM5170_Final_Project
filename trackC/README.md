# Track C starter v2: course generator, friction check, contact logger

Matches **parameter sheet v0.3** (the source of truth for course and friction values). Tested against the
gym-quadruped Go2 model in MuJoCo 3.x. The Quadruped-PyMPC controller itself has not been run with this code yet.

## Files

| File | What it does |
|---|---|
| `course.py` | Course geometry: lower flat, 10° ramp, upper flat. Height z(x) and which section a point is in |
| `terrain_gen.py` | Builds the MuJoCo scene from a course YAML: friction regions, triangulated tiles, walls, obstacles, checks |
| `courses/debug_v03.yaml` | One hand-designed example course: 8 regions (two crossing a crease), a gateway, a narrow passage |
| `visualize_course.py` | Plan view and side profile of a course, showing how regions were cut into tiles |
| `friction_check.py` | Measures the friction MuJoCo actually applies on every surface piece, flat and ramp |
| `contact_logger.py` | Per-step foot contacts, slip detection, wall and obstacle collisions, per-stance hold/slip events; straddle flag for evaluation only |
| `smoke_test.py` | Physics checks of the logger without the MPC |
| `course_debug_v03.png` | The example course, rendered by `visualize_course.py` |
| `course_spec.py` | Friction rules (C3), the parametric mid-ramp gap (A3.1), loading a course for any module |
| `start_pose.py` | Seeded start poses (A1.1) and the robust footprint's room to the walls |
| `planner_env.py` | Course file to global planner input (bounds, obstacles, start, goal) |
| `friction_map.py` | `query(x, y) -> (mu_plan, mu_lo)`; the prior map (0.5, 0.3) for stage 2 |
| `metrics.py` | Per-run evaluation metrics, including the slip rule |
| `batch.py`, `batch_sim.py` | Batch runner: seeded trials over gaps, variants and controllers, with summaries and plots |
| `courses/mixed_v1.yaml` | Evaluation course: gateway, mid-ramp barrier with swept gap, passage, friction patches |
| `courses/mixed_mu03_v1.yaml`, `courses/ramp_mu03_v1.yaml` | Test courses at friction 0.3 everywhere, the robust controller's design point |

Extra dependency over Quadruped-PyMPC: `pip install "shapely>=2.1" pyyaml matplotlib`.

## Run order

Run from the repository root, inside the project environment (see `SETUP.md`). Imports are package style
(`from trackC.terrain_gen import build`).

```bash
python -m trackC.visualize_course trackC/courses/debug_v03.yaml   # look at the course first
python -m trackC.terrain_gen trackC/courses/debug_v03.yaml        # install scene_debug_v03.xml into gym_quadruped
python -m trackC.friction_check trackC/courses/debug_v03.yaml     # every surface should measure its set value
python -m trackC.smoke_test trackC/courses/debug_v03.yaml         # logger physics checks
```

Seeded friction values: add `--seed N` to `terrain_gen.py`, `friction_check.py` or `visualize_course.py`. The
scene is then named `debug_v03_sN`, and the same seed always gives the same course.

In Quadruped-PyMPC: set `simulation_params['scene']` to the printed scene name, and pass a fixed float as
`friction_coeff` to `run_simulation` (the default range randomizes the floor, which our courses never touch, but
fixed values keep runs repeatable). The MPC's own friction assumption is `'mu': 0.5` in `config.py`, matching the
sheet's nominal controller μ.

## Verified results

Friction check on `debug_v03` (set → measured): every one of the 13 surface pieces measured within 0.011 of its
set value, including both pieces of `snow_crease` (lower flat and ramp) and `snow_top` (ramp and upper flat).

Smoke tests:

| Test | Expected | Measured |
|---|---|---|
| Flat ice (μ 0.30 since decision C3; 0.20 before), pushed sideways | sliding ratio 0.30 | 0.300 |
| Standing still on the ramp, all four feet | tan 10° = 0.176 | 0.176 |
| Ramp snow (μ 0.30), pushed downhill | sliding ratio 0.30 | 0.300 |
| Pushed toward the left wall | wall collision | `wall_left_lower` |
| Event kinds (test 1) | only `hold` / `slip`; no evaluation field in `learner_events()` | 76 events, hold and slip only, none leaked |

Straddle flag, checked separately by pushing the robot from ice across the ice/base edge: 2 of 23 stances were
flagged as straddles, both classified `slip` at r = 0.20 from their measurements, with `mu_true_min/max` = 0.20/0.50.

Geometry: every tile vertex lies on the course surface (or exactly 5 cm below it) to within 0.001 mm, and a
downward ray grid over the whole course hits a terrain tile at the correct height everywhere.

## What changed from v1, and why

1. **Three-section course from the sheet.** 3 m lower flat, 6 m ramp along the slope at 10° (rises 1.04 m),
   3 m upper flat, 3 m wide. Coordinates are the world frame (decision A1): origin at the back-right inner wall
   corner, x forward, y left (0 to 3 m), z up. The robot is placed at the course file's `start`, which is
   (0.8, 1.5) on the current courses: 0.8 m in front of the back wall, on the centerline. (Until task 2.3a the
   robot spawned at the origin and y ran from -1.5 to 1.5.)
2. **Polygonal regions on any section.** Regions are drawn in plan view. The generator clips them to each
   section (this is what splits a region at a crease), cuts each piece into triangles, and builds every triangle
   as a thin prism lying on its section's plane. Triangles are used because MuJoCo collides with convex shapes,
   and any polygon, including concave ones or the base surface with holes, splits into triangles.
3. **Walls on all four sides,** 0.5 m above the local surface, pitched along the ramp. Robot contact with a wall
   or obstacle is logged as a collision.
4. **Friction classes and seeds (decision C3, `course_spec.py`).** Every surface takes one value from
   {0.3, 0.4, 0.5, 0.6, 0.7, 0.8}; 0.3 is the lower limit everywhere, flat and ramp. Classes are fixed for the
   team: `low` 0.3, `medium` 0.5 (seeds draw 0.4 / 0.5 / 0.6), `high` 0.8 (seeds draw 0.7 / 0.8). Base ground is
   `friction.base` (0.5) and never changes with the seed. An explicit `mu` must be in the set. Course files with
   the old keys (`friction_classes`, `randomize_ranges`, `ramp_mu_floor`, `base_class`) are rejected with the fix.
   *(Until task 2.3b: classes 0.20 / 0.50 / 0.80 with continuous seeded ranges and a 0.25 ramp floor.)*
5. **Checks that stop a bad course:** ramp friction at or below tan θ, start or goal closer than 0.5 m to a wall
   or than `obstacle_clearance` (default 1.0 m, decision A3.3) to an obstacle, or pieces that don't exactly cover
   the course.
5b. **Mid-ramp gap (decision A3.1).** A `mid_ramp_gap` block becomes a barrier attached to the right wall, leaving
   `gap` to the left wall, plus a `gap_patch` region of class `variant` (`low` or `high`). `terrain_gen`,
   `visualize_course` and `friction_check` take `--gap` and `--variant`; overridden scenes are named
   `<course>_g<gap>_<variant>[_s<seed>]`. `planner_env.planner_problem` gives the planner the same obstacles.
5c. **Start zone and robust footprint room (decision A1.1, `start_pose.py`).** Each course has a `start_zone`;
   `sample_start(cfg, seed)` draws x, y and yaw uniformly from it, with its own seed. The build checks that every
   pose in the zone, and the goal at any heading within 15°, leaves each footprint circle 0.64 m from the walls
   (radius 0.194 + margin 0.05 + plan B tube 0.373 + heading 0.023). Facing along x, that puts the CoM at least
   0.873 m from the back and end walls, so start zones begin at x = 0.9 m. Goals sit 1.0 m from the end wall (x = 10.91 on the ramp courses, 11.0 on flat_v1). `robust_planning: false` skips this for
   legacy layouts (`debug_v03`).
6. **Logger fix: force ratio in the surface frame.** v1 computed |f_xy| / f_z, which is only right on flat
   ground. On the ramp, friction acts along the surface, so v2 splits each foot force into the part along the
   contact normal and the part tangent to it. Test 2 above is the check: world-frame math would give about 0.

7. **The learner sees only what a robot can measure.** v2 originally labeled a stance that touched two regions as
   `kind = "straddle"` and excluded it, which used simulator knowledge of where the boundaries are. Now every stance
   is a `hold` or a `slip`, decided from its force ratio and foot velocity alone. The straddle flag, the region
   names and the true friction are still recorded, but only as evaluation columns (`EVAL_FIELDS`).
   `learner_events()` strips them; feed the learner from that. Boundaries are found only by the disagreement test.
   For a straddle, `mu_true` is NaN and `mu_true_min` / `mu_true_max` give the two sides, so evaluation can count
   holds with `r > mu_true_min` (certificates that overstate the lower side).

## Two things the tests taught us

- **Single-foot ratios include internal forces.** Standing still, each foot reads a ratio of about 0.24 even on
  flat ground, because the legs push against each other; those forces cancel in the four-foot sum. For learning
  this is fine: a foot that held at ratio r still proves μ ≥ r. But slip detection and anything that compares a
  foot's ratio to tan θ must keep it in mind.
- **The straddle band is about 1 cm.** The foot sinks about 3 mm into the soft contact, so it can touch two tiles
  within roughly √(2 × 0.022 m × 0.003 m) ≈ 1 cm of a boundary.

## What is fixed and what varies

A course file fixes the region shapes and obstacle positions; `debug_v03` is one example layout. Friction values
vary with `--seed`. Obstacles can sit on any section, including the ramp: their base is buried below the slope along
their full length and their top is at least `height` above the highest surface point under them (checked: a 0.4 m
obstacle on the ramp stands 0.40 m above the surface on its uphill side and 0.50 m on its downhill side).

## Batch runner (tasks 2.3f to 2.3h)

```bash
python -m trackC.batch --course trackC/courses/mixed_v1.yaml --gaps 0.6:1.1:0.1 --variants low high \
    --seeds 20 --controllers nominal_mpc robust --workers 2
python -m trackC.batch --resume data/batch/<timestamp>               # finish an interrupted sweep
python -m trackC.batch --summarize data/batch/<timestamp> --publish results/batch/<name>
```

Seed i sets both the friction draw and the start pose (separate generators); every controller gets the same seeds.
Scenes are built once per (gap, variant, seed); plans once per (tube, gap, seed); each run is its own process.
Results: `results/<job>.json` per run, then `runs.csv`, `summary.csv`, `summary.md`, `pass_rate.png` and
`time_to_goal.png` in the run folder (`data/batch/`, ignored by git). `--publish` copies the summaries into the repo.

Controllers available now:

| Name | Plan | Low level | Notes |
|---|---|---|---|
| `robust_follower` | Full tube (0.373 + 0.023 m) | Per-foot MPC, cones at mu_lo = 0.3, path follower at 0.2 m/s | Interim robust: no tube feedback |
| `robust` | Jacob's `planner_adapter`, inflated by its own tube | Mid-layer tube MPC (QP + LQR) on per-foot MPC, cones at mu_lo = 0.3 | Planned inside the job from the spawn pose; settings as `run_midlayer --controller tube` |
| `nominal_mpc` | `planner_adapter` with no tube (footprint + 0.05 m + heading allowance) | Same mid layer and cones as `robust`, no tube tightening in the QP | `robust` with only the tube removed (`MidLayerConfig.use_tube = False`); tube metrics are against the tube `robust` would use |

Retired: `nominal` (stage 1 baseline: no tube, per-foot MPC with cones at 0.5, path follower at 0.4 m/s), replaced by
`nominal_mpc` on Dec 9, 2026. Its settings stay in `CONTROLLERS`, so old runs still resume and summarize, but new sweeps
refuse it; delete its `retired` key in `trackC/batch.py` to run it again.

`learned` (3.3) and `oracle` are listed but refused until their pieces land. `batch_sim.py` runs one job: it calls
`run_waypoints.run()` with the job's start pose and either the planned path (path controllers) or the mid layer
(`robust`). A progress bar at the bottom of the terminal shows jobs done, outcome counts and time left; each job's
output goes to `<run>/stdout/` and each plan's solver output to `<run>/plans/*.log`.

Robust runs also report how much of their tube they used (`metrics.tube_metrics`): the CoM's distance from the
planned path over the plan's tube radius (median and worst), seconds outside it, and the mid layer's own tube checks.
Each robust run saves its plan (reference path and tube radius) to `<run>/plans/<job>.npz`.

**Poster figures** (drawn at printed size, all text 24 pt or larger):

| Figure | Command |
|---|---|
| P1 course plan view | `python -m trackC.poster_course trackC/courses/mixed_v1.yaml [--log <run>/results/<robust job>.json]` (`--log` adds the planned path, its tube and the robot's path) |
| P3 outcomes vs gap | written by the batch summary as `<run>/poster_outcomes.png` |
| P4 path error vs tube | `python -m trackC.poster_tube <run>/results/<robust job>.json` |

**Slips** (`metrics.slip_windows`). A foot slips at the first 20 ms window in which it is in contact, the controller
commands stance (normal force > 10 N), the measured normal force is > 5 N, it moves faster than 0.05 m/s along the
surface, the commanded friction ratio exceeds the measured one by more than 0.02 (the ground gave less than asked),
and it did not slow by more than 0.02 m/s (not coasting after landing). The measured ratio in that window is the
friction label. Landing slides (the foot coasting to a stop after touchdown, 50 ms and 14 mm on median) are not
slips. Checked on recorded ramp runs: 0.5 ground with cones 0.5, 3 slips labeled 0.50; 0.3 ground with cones 0.3,
38 slips labeled 0.30; 0.3 ground with cones 0.5, 24 slips labeled 0.30, then a fall.

**Friction pyramid.** Quadruped-PyMPC limits each horizontal force axis separately (|f_x|, |f_y| <= mu f_n), so
the combined ratio can reach sqrt(2) mu: up to 0.42 with cones at 0.3. That is why the 0.3 / 0.3 run still slips,
and it breaks decision B4's assumption that cones at mu_lo never ask for more than the ground has. Raised with
track A; `limit_fraction` measures how often feet sit at the pyramid limit (half the stance time in that run).

## Not done yet

- Seeded random **layouts** (the sheet's second phase): region shapes and obstacle positions drawn per seed,
  including obstacles on the ramp. Only friction values are seeded so far.
- Narrow-passage width is a 0.7 m placeholder until the robust tube radius is measured.
- `contact_logger.py` still uses the old slip rule (every landing slide is a slip); it should switch to
  `metrics.slip_windows` before stage 3 uses its events as friction labels.
- Batch: tube drift (needs the mid layer's nominal trajectory), `robust`, `learned` and `oracle` controllers.
