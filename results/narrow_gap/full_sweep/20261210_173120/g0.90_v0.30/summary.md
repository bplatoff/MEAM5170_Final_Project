# Batch summary: 20261210_173122

Course `trackC/courses/mixed_v1.yaml`, commit ca2dbe2 (uncommitted changes), timeout 120.0 s.

- **nominal_mpc**: 'robust' with the tube removed: same QP, LQR, cones at mu_lo = 0.3 and margins, but no QP tightening and a plan inflated by footprint + 0.05 m + heading allowance only. Isolates what the tube buys
- **margin10**: fixed-margin baseline: nominal_mpc (cones 0.3, no tube) with a 10 cm safety margin per footprint circle instead of 5 cm, in both the plan and the QP
- **margin20**: fixed-margin baseline: as margin10 with a 20 cm margin
- **robust**: mid-layer tube MPC (QP + LQR) with cones at mu_lo = 0.3, on a plan from Jacob's planner_adapter inflated by its own tube; settings as trackA.sim.run_midlayer --controller tube

| controller | cap [m/s] | variant | gap [m] | runs | pass | success / collision / fall / timeout / no plan / crashed | time to goal [s] | ramp [s] | min body clearance [m] | max tube used | path error / tube, median (worst) | slips / run | time at limit | speed [m/s] | cross-track max / p95 [m] | lag max [m] | clipped | outside model |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| margin10 | 0.30 | low | 0.90 | 1 | 0% | 0 / 1 / 0 / 0 / 0 / 0 | n/a | n/a | 0.011 | 3.93 | 2.20 (6.01) | 12.0 | 0.44 | 0.26 | 0.365 / 0.245 | 2.237 | 0.76 | 1 |
| margin20 | 0.30 | low | 0.90 | 1 | 0% | 0 / 1 / 0 / 0 / 0 / 0 | n/a | n/a | -0.002 | 3.61 | 2.39 (6.28) | 7.0 | 0.43 | 0.27 | 0.442 / 0.352 | 2.323 | 0.78 | 1 |
| nominal_mpc | 0.30 | low | 0.90 | 1 | 0% | 0 / 1 / 0 / 0 / 0 / 0 | n/a | n/a | 0.000 | 4.97 | 2.35 (6.44) | 13.0 | 0.42 | 0.26 | 0.318 / 0.246 | 2.399 | 0.77 | 1 |
| robust | 0.30 | low | 0.90 | 1 | 0% | 0 / 0 / 0 / 0 / 1 / 0 | n/a | n/a | n/a | n/a | n/a (n/a) | n/a | n/a | n/a | n/a / n/a | n/a | n/a | 0 |
