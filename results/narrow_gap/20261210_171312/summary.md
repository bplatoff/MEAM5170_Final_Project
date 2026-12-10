# Batch summary: 20261210_171312

Course `trackC/courses/mixed_v1.yaml`, commit 94b385d (uncommitted changes), timeout 120.0 s.

- **nominal_mpc**: 'robust' with the tube removed: same QP, LQR, cones at mu_lo = 0.3 and margins, but no QP tightening and a plan inflated by footprint + 0.05 m + heading allowance only. Isolates what the tube buys
- **margin10**: fixed-margin baseline: nominal_mpc (cones 0.3, no tube) with a 10 cm safety margin per footprint circle instead of 5 cm, in both the plan and the QP
- **margin20**: fixed-margin baseline: as margin10 with a 20 cm margin
- **robust**: mid-layer tube MPC (QP + LQR) with cones at mu_lo = 0.3, on a plan from Jacob's planner_adapter inflated by its own tube; settings as trackA.sim.run_midlayer --controller tube

| controller | cap [m/s] | variant | gap [m] | runs | pass | success / collision / fall / timeout / no plan / crashed | time to goal [s] | ramp [s] | min body clearance [m] | max tube used | path error / tube, median (worst) | slips / run | time at limit | speed [m/s] | cross-track max / p95 [m] | lag max [m] | clipped | outside model |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| margin10 | 0.30 | low | 1.35 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 39.9 | 27.7 | 0.106 | 0.08 | 2.19 (5.63) | 10.0 | 0.41 | 0.26 | 0.227 / 0.186 | 2.094 | 0.77 | 1 |
| margin20 | 0.30 | low | 1.35 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 40.8 | 28.4 | 0.055 | 1.58 | 2.31 (6.04) | 12.0 | 0.41 | 0.26 | 0.376 / 0.302 | 2.252 | 0.77 | 1 |
| nominal_mpc | 0.30 | low | 1.35 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 40.2 | 28.0 | 0.093 | 0.80 | 2.32 (5.79) | 7.0 | 0.40 | 0.26 | 0.231 / 0.164 | 2.158 | 0.77 | 1 |
| robust | 0.30 | low | 1.35 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 38.6 | 27.6 | 0.368 | 0.22 | 0.69 (3.24) | 10.0 | 0.42 | 0.28 | 0.120 / 0.074 | 1.209 | 0.79 | 1 |

Smallest gap cleared in at least 80% of runs (A3.5):

- margin10, low patch: 1.35 m
- margin20, low patch: 1.35 m
- nominal_mpc, low patch: 1.35 m
- robust, low patch: 1.35 m
