# Batch summary: 20261210_174303

Course `trackC/courses/mixed_v1.yaml`, commit ca2dbe2 (uncommitted changes), timeout 120.0 s.

- **nominal_mpc**: 'robust' with the tube removed: same QP, LQR, cones at mu_lo = 0.3 and margins, but no QP tightening and a plan inflated by footprint + 0.05 m + heading allowance only. Isolates what the tube buys
- **margin10**: fixed-margin baseline: nominal_mpc (cones 0.3, no tube) with a 10 cm safety margin per footprint circle instead of 5 cm, in both the plan and the QP
- **margin20**: fixed-margin baseline: as margin10 with a 20 cm margin
- **robust**: mid-layer tube MPC (QP + LQR) with cones at mu_lo = 0.3, on a plan from Jacob's planner_adapter inflated by its own tube; settings as trackA.sim.run_midlayer --controller tube

| controller | cap [m/s] | variant | gap [m] | runs | pass | success / collision / fall / timeout / no plan / crashed | time to goal [s] | ramp [s] | min body clearance [m] | max tube used | path error / tube, median (worst) | slips / run | time at limit | speed [m/s] | cross-track max / p95 [m] | lag max [m] | clipped | outside model |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| margin10 | 0.25 | low | 1.35 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 43.3 | 28.5 | 0.161 | -2.51 | 0.98 (3.21) | 11.0 | 0.39 | 0.24 | 0.198 / 0.109 | 1.198 | 0.70 | 1 |
| margin20 | 0.25 | low | 1.35 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 43.7 | 28.8 | 0.232 | -5.90 | 0.98 (3.39) | 11.0 | 0.40 | 0.24 | 0.236 / 0.199 | 1.247 | 0.71 | 1 |
| nominal_mpc | 0.25 | low | 1.35 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 43.3 | 28.3 | 0.131 | -1.05 | 0.86 (3.19) | 8.0 | 0.39 | 0.24 | 0.218 / 0.134 | 1.178 | 0.70 | 1 |
| robust | 0.25 | low | 1.35 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 45.6 | 28.5 | 0.442 | 0.03 | 0.01 (0.12) | 3.0 | 0.40 | 0.23 | 0.020 / 0.012 | 0.046 | 0.31 | 0 |

Smallest gap cleared in at least 80% of runs (A3.5):

- margin10, low patch: 1.35 m
- margin20, low patch: 1.35 m
- nominal_mpc, low patch: 1.35 m
- robust, low patch: 1.35 m
