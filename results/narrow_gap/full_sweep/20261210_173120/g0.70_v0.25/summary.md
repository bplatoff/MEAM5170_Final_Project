# Batch summary: 20261210_180041

Course `trackC/courses/mixed_v1.yaml`, commit ca2dbe2 (uncommitted changes), timeout 120.0 s.

- **nominal_mpc**: 'robust' with the tube removed: same QP, LQR, cones at mu_lo = 0.3 and margins, but no QP tightening and a plan inflated by footprint + 0.05 m + heading allowance only. Isolates what the tube buys
- **margin10**: fixed-margin baseline: nominal_mpc (cones 0.3, no tube) with a 10 cm safety margin per footprint circle instead of 5 cm, in both the plan and the QP
- **margin20**: fixed-margin baseline: as margin10 with a 20 cm margin
- **robust**: mid-layer tube MPC (QP + LQR) with cones at mu_lo = 0.3, on a plan from Jacob's planner_adapter inflated by its own tube; settings as trackA.sim.run_midlayer --controller tube

| controller | cap [m/s] | variant | gap [m] | runs | pass | success / collision / fall / timeout / no plan / crashed | time to goal [s] | ramp [s] | min body clearance [m] | max tube used | path error / tube, median (worst) | slips / run | time at limit | speed [m/s] | cross-track max / p95 [m] | lag max [m] | clipped | outside model |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| margin10 | 0.25 | low | 0.70 | 1 | 0% | 0 / 1 / 0 / 0 / 0 / 0 | n/a | n/a | 0.001 | 3.59 | 1.35 (4.75) | 9.0 | 0.40 | 0.24 | 0.384 / 0.325 | 1.735 | 0.73 | 1 |
| margin20 | 0.25 | low | 0.70 | 1 | 0% | 0 / 0 / 0 / 0 / 1 / 0 | n/a | n/a | n/a | n/a | n/a (n/a) | n/a | n/a | n/a | n/a / n/a | n/a | n/a | 0 |
| nominal_mpc | 0.25 | low | 0.70 | 1 | 0% | 0 / 1 / 0 / 0 / 0 / 0 | n/a | n/a | 0.003 | 3.43 | 1.34 (4.55) | 10.0 | 0.41 | 0.24 | 0.382 / 0.346 | 1.658 | 0.73 | 1 |
| robust | 0.25 | low | 0.70 | 1 | 0% | 0 / 0 / 0 / 0 / 1 / 0 | n/a | n/a | n/a | n/a | n/a (n/a) | n/a | n/a | n/a | n/a / n/a | n/a | n/a | 0 |
