# Task 2.6: stage 2 end to end on `mixed_v1`, gap 1.1 m

*Nov 27, 2026. Jacob (track A).*

**Result: 6/6 runs reach the goal with the tube active.** No contact, at least 0.33 m clearance, worst error 2.1 cm from the plan (8% of the tube). This meets 2.6's exit criterion (`docs/plan.md`: "robot completes the obstacle courses with the tube active") at the top of the evaluation range.

## Setup

| | |
|---|---|
| Course | `trackC/courses/mixed_v1.yaml`, mid-ramp gap 1.1 m, both patch variants (`low` 0.3, `high` 0.7 or 0.8 around the gap), friction seed = start seed |
| Starts | `trackC.start_pose.sample_start`, seeds 0, 1, 2 (same poses for both variants) |
| Planner | Two-pass robust plan, three circles, tube 26.3 cm, through `trackA/mid_layer/planner_adapter.py` with Track C's loader (`load_course_cfg`, `planner_env.obstacle_polygons`) |
| Mid layer | Tube MPC: QP from the measured state + LQR, lag-inverse velocity command (B3, revised) |
| Low level | `perfoot` MPC, cones at μ_lo = 0.3, 16-face pyramid |
| Pushes | None |
| Code | `3fc042b` on `trackA-2-6-runs`, which is `trackA-2-6` plus the 16-face, no-δ friction variant. Its code matches this branch apart from comments and the build-lock file name (PR #19), which does not affect the simulation |
| Command | `bash trackA/results/stage2_26/run_stage2.sh <fixed copy of 3fc042b> <repo> 1.1 0 1 2` (runs `python -m trackA.sim.run_midlayer --course trackC/courses/mixed_v1.yaml --gap 1.1 --variant low/high --seed s --sampled-start --controller tube --timeout 150`) |
| Logs | `data/stage2_26/20261127_043500/` (not in git). Table made with `python trackA/results/stage2_26/summarize.py <log folder> trackA/results/stage2_26/mixed_v1_g110` |

## Runs

Time and ramp time are in s, and clearance in m. "Crossing y" is where the CoM passed the barrier; the opening is y = 1.90 to 3.00 m.

| variant | seed | start (x, y, yaw) | outcome | time | ramp time | contact steps | min clearance | worst error [cm] | error / tube | crossing y | plan T [s] | worst QP [ms] | low-level failures |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| low | 0 | 1.15, 0.98, +0.5° | goal | 66.56 | 38.41 | 0 | 0.335 | 2.1 | 0.08 | 2.46 to 2.48 | 69.2 | 24.3 | 0 |
| low | 1 | 1.15, 1.51, −14.9° | goal | 65.39 | 37.93 | 0 | 0.333 | 2.0 | 0.08 | 2.46 to 2.48 | 68.0 | 15.7 | 0 |
| low | 2 | 1.03, 1.71, +9.2° | goal | 66.56 | 38.28 | 0 | 0.332 | 2.1 | 0.08 | 2.46 to 2.48 | 69.2 | 33.0 | 0 |
| high | 0 | 1.15, 0.98, +0.5° | goal | 66.56 | 38.41 | 0 | 0.335 | 2.1 | 0.08 | 2.46 to 2.48 | 69.2 | 16.4 | 0 |
| high | 1 | 1.15, 1.51, −14.9° | goal | 65.39 | 37.93 | 0 | 0.333 | 2.0 | 0.08 | 2.46 to 2.48 | 68.0 | 15.9 | 0 |
| high | 2 | 1.03, 1.71, +9.2° | goal | 66.56 | 38.28 | 0 | 0.331 | 2.1 | 0.08 | 2.46 to 2.48 | 69.2 | 24.0 | 0 |

Every plan succeeded on its first attempt. No QP fell back to its previous solution, and no velocity command saturated. The worst QP solve was 33 ms (budget 100 ms) with 6 runs in parallel. Full columns are in `runs.csv`.

## Notes

- **The two variants give the same runs** (times equal, clearances within 1 mm). This is expected: the robust baseline assumes μ_lo = 0.3 everywhere, so it plans and walks the same way over a high patch. The variants should differ only for the learned controller (stage 3).
- **Planning at 1.1 m needs the corridor warm start.** The planner's A* finds no route at 1.1 m (the inflated body leaves a corridor of about 2 cm, finer than its grid), so the adapter seeds the planner with a path through the middle of each opening (`corridor_seed`, used only when A* fails). All six plans used it (the plan info records `seed: corridor`; planner friction 0.11 g on the ramp). The planner still enforces every constraint. The plans' clearance to the inflated obstacles is 0.00 cm: 1.1 m is about the narrowest gap this robust plan fits through, so it is close to the robust minimum gap (A3.1 guessed about 1.0 m). A fix in Austin's A* would remove the workaround.
- **The robot follows the plan closely.** It crosses the barrier about 2 cm left of the opening's centre, with yaw under 1.4°, and clears it by 0.33 m.
- **Not covered here:**
  - pushes or other disturbances;
  - gaps below 1.1 m;
  - 20 seeds per gap, which is task 2.7;
  - runs through Ben's batch runner: its `robust` slot can use `trackA.sim.run_midlayer.midlayer_factory` with `plan_from_trajectory`.
