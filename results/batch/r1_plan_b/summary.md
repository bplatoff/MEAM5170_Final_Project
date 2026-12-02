# Batch summary: 20261202_023105

Course `trackC/courses/mixed_v1.yaml`, commit 97565f3 (uncommitted changes), timeout 150.0 s.

- **nominal**: stage 1: per-foot MPC with cones at 0.5, path follower on a plan with no tube
- **robust**: mid-layer tube MPC (QP + LQR) with cones at mu_lo = 0.3, on a plan from Jacob's planner_adapter inflated by its own tube; settings as trackA.sim.run_midlayer --controller tube

| controller | variant | gap [m] | runs | pass | success / collision / fall / timeout / no plan / crashed | time to goal [s] | ramp [s] | min body clearance [m] | max tube used | path error / tube, median (worst) | slips / run | time at limit |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| nominal | high | 1.20 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 34.6 | 21.7 | 0.116 | n/a | n/a (n/a) | 28.6 | 0.14 |
| nominal | high | 1.35 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 35.6 | 22.8 | 0.111 | n/a | n/a (n/a) | 33.4 | 0.14 |
| nominal | high | 1.50 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 34.1 | 21.4 | 0.108 | n/a | n/a (n/a) | 26.4 | 0.14 |
| nominal | high | 1.75 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 34.5 | 21.9 | 0.101 | n/a | n/a (n/a) | 28.4 | 0.14 |
| nominal | high | 2.00 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 35.7 | 23.1 | 0.126 | n/a | n/a (n/a) | 33.8 | 0.14 |
| nominal | low | 1.20 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 34.5 | 21.6 | 0.121 | n/a | n/a (n/a) | 109.0 | 0.14 |
| nominal | low | 1.35 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 35.5 | 22.6 | 0.120 | n/a | n/a (n/a) | 112.4 | 0.14 |
| nominal | low | 1.50 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 36.3 | 23.5 | 0.115 | n/a | n/a (n/a) | 117.2 | 0.13 |
| nominal | low | 1.75 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 39.9 | 27.2 | 0.109 | n/a | n/a (n/a) | 132.2 | 0.13 |
| nominal | low | 2.00 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 38.1 | 25.4 | 0.126 | n/a | n/a (n/a) | 123.4 | 0.13 |
| robust | high | 1.20 | 5 | 0% | 0 / 0 / 0 / 0 / 5 / 0 | n/a | n/a | n/a | n/a | n/a (n/a) | n/a | n/a |
| robust | high | 1.35 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 69.4 | 44.7 | 0.443 | 0.03 | 0.01 (0.04) | 2.2 | 0.31 |
| robust | high | 1.50 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 65.8 | 41.0 | 0.495 | -0.03 | 0.01 (0.05) | 2.0 | 0.34 |
| robust | high | 1.75 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 66.7 | 36.5 | 0.495 | -0.03 | 0.01 (0.09) | 2.0 | 0.33 |
| robust | high | 2.00 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 65.5 | 33.3 | 0.494 | -0.02 | 0.01 (0.08) | 0.6 | 0.31 |
| robust | low | 1.20 | 5 | 0% | 0 / 0 / 0 / 0 / 5 / 0 | n/a | n/a | n/a | n/a | n/a (n/a) | n/a | n/a |
| robust | low | 1.35 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 69.3 | 44.4 | 0.444 | 0.03 | 0.01 (0.04) | 2.6 | 0.31 |
| robust | low | 1.50 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 65.8 | 41.0 | 0.495 | -0.03 | 0.01 (0.05) | 3.2 | 0.33 |
| robust | low | 1.75 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 66.7 | 36.8 | 0.495 | -0.03 | 0.01 (0.09) | 3.8 | 0.32 |
| robust | low | 2.00 | 5 | 100% | 5 / 0 / 0 / 0 / 0 / 0 | 65.5 | 33.3 | 0.494 | -0.02 | 0.01 (0.08) | 1.4 | 0.30 |

Smallest gap cleared in at least 80% of runs (A3.5):

- nominal, high patch: 1.20 m
- nominal, low patch: 1.20 m
- robust, high patch: 1.35 m
- robust, low patch: 1.35 m
