# Batch summary: 20261210_165750

Course `trackC/courses/mixed_v1.yaml`, commit 94b385d (uncommitted changes), timeout 120.0 s.

- **nominal_mpc**: 'robust' with the tube removed: same QP, LQR, cones at mu_lo = 0.3 and margins, but no QP tightening and a plan inflated by footprint + 0.05 m + heading allowance only. Isolates what the tube buys
- **margin10**: fixed-margin baseline: nominal_mpc (cones 0.3, no tube) with a 10 cm safety margin per footprint circle instead of 5 cm, in both the plan and the QP
- **margin20**: fixed-margin baseline: as margin10 with a 20 cm margin
- **robust**: mid-layer tube MPC (QP + LQR) with cones at mu_lo = 0.3, on a plan from Jacob's planner_adapter inflated by its own tube; settings as trackA.sim.run_midlayer --controller tube

| controller | cap [m/s] | variant | gap [m] | runs | pass | success / collision / fall / timeout / no plan / crashed | time to goal [s] | ramp [s] | min body clearance [m] | max tube used | path error / tube, median (worst) | slips / run | time at limit | speed [m/s] | cross-track max / p95 [m] | lag max [m] | clipped | outside model |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| margin10 | 0.30 | low | 1.30 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 40.8 | 28.5 | 0.059 | 1.99 | 2.34 (5.96) | 11.0 | 0.41 | 0.26 | 0.301 / 0.214 | 2.220 | 0.77 | 1 |
| margin20 | 0.30 | low | 1.30 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 41.1 | 28.5 | 0.043 | 1.79 | 2.32 (5.93) | 15.0 | 0.42 | 0.26 | 0.390 / 0.299 | 2.209 | 0.76 | 1 |
| nominal_mpc | 0.30 | low | 1.30 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 40.2 | 28.0 | 0.087 | 1.01 | 2.31 (5.78) | 10.0 | 0.40 | 0.26 | 0.253 / 0.186 | 2.156 | 0.77 | 1 |
| robust | 0.30 | low | 1.30 | 1 | 0% | 0 / 0 / 0 / 0 / 1 / 0 | n/a | n/a | n/a | n/a | n/a (n/a) | n/a | n/a | n/a | n/a / n/a | n/a | n/a | 0 |

Smallest gap cleared in at least 80% of runs (A3.5):

- margin10, low patch: 1.30 m
- margin20, low patch: 1.30 m
- nominal_mpc, low patch: 1.30 m
