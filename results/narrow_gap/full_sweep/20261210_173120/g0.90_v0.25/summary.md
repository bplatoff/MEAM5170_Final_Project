# Batch summary: 20261210_175124

Course `trackC/courses/mixed_v1.yaml`, commit ca2dbe2 (uncommitted changes), timeout 120.0 s.

- **nominal_mpc**: 'robust' with the tube removed: same QP, LQR, cones at mu_lo = 0.3 and margins, but no QP tightening and a plan inflated by footprint + 0.05 m + heading allowance only. Isolates what the tube buys
- **margin10**: fixed-margin baseline: nominal_mpc (cones 0.3, no tube) with a 10 cm safety margin per footprint circle instead of 5 cm, in both the plan and the QP
- **margin20**: fixed-margin baseline: as margin10 with a 20 cm margin
- **robust**: mid-layer tube MPC (QP + LQR) with cones at mu_lo = 0.3, on a plan from Jacob's planner_adapter inflated by its own tube; settings as trackA.sim.run_midlayer --controller tube

| controller | cap [m/s] | variant | gap [m] | runs | pass | success / collision / fall / timeout / no plan / crashed | time to goal [s] | ramp [s] | min body clearance [m] | max tube used | path error / tube, median (worst) | slips / run | time at limit | speed [m/s] | cross-track max / p95 [m] | lag max [m] | clipped | outside model |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| margin10 | 0.25 | low | 0.90 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 44.8 | 28.5 | 0.107 | 0.20 | 0.73 (3.07) | 13.0 | 0.41 | 0.24 | 0.279 / 0.243 | 1.132 | 0.66 | 1 |
| margin20 | 0.25 | low | 0.90 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 44.7 | 30.9 | 0.034 | 1.87 | 1.24 (4.15) | 10.0 | 0.39 | 0.24 | 0.288 / 0.247 | 1.526 | 0.74 | 1 |
| nominal_mpc | 0.25 | low | 0.90 | 1 | 100% | 1 / 0 / 0 / 0 / 0 / 0 | 44.8 | 28.9 | 0.049 | 1.68 | 0.95 (3.36) | 13.0 | 0.39 | 0.24 | 0.280 / 0.221 | 1.244 | 0.69 | 1 |
| robust | 0.25 | low | 0.90 | 1 | 0% | 0 / 0 / 0 / 0 / 1 / 0 | n/a | n/a | n/a | n/a | n/a (n/a) | n/a | n/a | n/a | n/a / n/a | n/a | n/a | 0 |

Smallest gap cleared in at least 80% of runs (A3.5):

- margin10, low patch: 0.90 m
- margin20, low patch: 0.90 m
- nominal_mpc, low patch: 0.90 m
