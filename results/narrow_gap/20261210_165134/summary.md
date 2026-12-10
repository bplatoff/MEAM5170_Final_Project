# Batch summary: 20261210_165134

Course `trackC/courses/mixed_v1.yaml`, commit 94b385d (uncommitted changes), timeout 120.0 s.

- **nominal_mpc**: 'robust' with the tube removed: same QP, LQR, cones at mu_lo = 0.3 and margins, but no QP tightening and a plan inflated by footprint + 0.05 m + heading allowance only. Isolates what the tube buys
- **margin10**: fixed-margin baseline: nominal_mpc (cones 0.3, no tube) with a 10 cm safety margin per footprint circle instead of 5 cm, in both the plan and the QP
- **margin20**: fixed-margin baseline: as margin10 with a 20 cm margin
- **robust**: mid-layer tube MPC (QP + LQR) with cones at mu_lo = 0.3, on a plan from Jacob's planner_adapter inflated by its own tube; settings as trackA.sim.run_midlayer --controller tube

| controller | cap [m/s] | variant | gap [m] | runs | pass | success / collision / fall / timeout / no plan / crashed | time to goal [s] | ramp [s] | min body clearance [m] | max tube used | path error / tube, median (worst) | slips / run | time at limit | speed [m/s] | cross-track max / p95 [m] | lag max [m] | clipped | outside model |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| margin10 | 0.30 | low | 0.70 | 1 | 0% | 0 / 1 / 0 / 0 / 0 / 0 | n/a | n/a | -0.007 | 3.98 | 2.45 (6.90) | 10.0 | 0.44 | 0.26 | 0.578 / 0.479 | 2.529 | 0.78 | 1 |
| margin20 | 0.30 | low | 0.70 | 1 | 0% | 0 / 0 / 0 / 0 / 1 / 0 | n/a | n/a | n/a | n/a | n/a (n/a) | n/a | n/a | n/a | n/a / n/a | n/a | n/a | 0 |
| nominal_mpc | 0.30 | low | 0.70 | 1 | 0% | 0 / 1 / 0 / 0 / 0 / 0 | n/a | n/a | -0.010 | 3.94 | 2.41 (6.76) | 12.0 | 0.44 | 0.26 | 0.599 / 0.518 | 2.464 | 0.78 | 1 |
| robust | 0.30 | low | 0.70 | 1 | 0% | 0 / 0 / 0 / 0 / 1 / 0 | n/a | n/a | n/a | n/a | n/a (n/a) | n/a | n/a | n/a | n/a / n/a | n/a | n/a | 0 |
