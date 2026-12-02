# Three-circle and measured-state MPC comparison (J8, J9)

Logs: `/home/jacob/quad_ws/MEAM5170_Final_Project/data/compare_midlayer/20261127_004110`. Three-circle footprint, friction cones at 0.3. `midlayer_test_v1` has 1.7 m openings and `midlayer_gap125_v1` has 1.25 m openings. Push = 1.5 s sideways force toward the nearest obstacle at each of the three obstacle groups. **Error is the distance from the planner's reference at the same time**, for every version. "Outside tube" means that error exceeded the planner's full tube (0.263 m). QP times were measured with several runs in parallel.

Code: commit `dd673d203c` on `HEAD` (clean).

| course | version | push [m/s²] | goal | falls | runs with contact | mean time [s] | worst error [cm] | worst error / tube | runs outside tube | worst yaw error [rad] | saturated updates | min body clearance [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP carried | 1 | 1/1 | 0 | 0 | 65.9 | 10.7 | 0.41 | 0 | 0.038 | 0 | 0.301 |
| midlayer_test_v1 | QP measured | 1 | 1/1 | 0 | 1 | 65.8 | 75.2 | 2.86 | 1 | 0.377 | 565 | 0.098 |
| midlayer_test_v1 | QP carried | 1.25 | 0/4 | 4 | 0 | n/a | 41.6 | 1.58 | 4 | 0.320 | 221 | 0.141 |
| midlayer_test_v1 | QP measured | 1.25 | 4/4 | 0 | 2 | 65.6 | 64.0 | 2.43 | 3 | 0.159 | 1190 | -1.000 |

## QP

| course | version | push [m/s²] | solves | fallbacks | tube slack solves | body slack solves | speed slack solves | max body slack [cm] | over 100 ms | worst p99 [ms] | worst [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP carried | 1 | 659 | 0 | 0 | 0 | 0 | 0.00 | 0 | 20.7 | 63.0 |
| midlayer_test_v1 | QP measured | 1 | 659 | 0 | 45 | 8 | 48 | 4.46 | 42 | 267.5 | 919.9 |
| midlayer_test_v1 | QP carried | 1.25 | 1417 | 0 | 0 | 0 | 0 | 0.00 | 0 | 38.1 | 79.6 |
| midlayer_test_v1 | QP measured | 1.25 | 2623 | 0 | 58 | 21 | 99 | 9.76 | 71 | 260.1 | 463.3 |
