# Three-circle and measured-state MPC comparison (J8, J9)

Logs: `/home/jacob/quad_ws/MEAM5170_Final_Project/data/compare_midlayer/20261127_101408`. Three-circle footprint, friction cones at 0.3. `midlayer_test_v1` has 1.7 m openings and `midlayer_gap125_v1` has 1.25 m openings. Push = 1.5 s sideways force toward the nearest obstacle at each of the three obstacle groups. **Error is the distance from the planner's reference at the same time**, for every version. "Outside tube" means that error exceeded the planner's full tube (0.263 m). QP times were measured with several runs in parallel.

Code: commit `bb5bb11733` on `HEAD` (clean).

| course | version | push [m/s²] | goal | falls | runs with contact | mean time [s] | worst error [cm] | worst error / tube | runs outside tube | worst yaw error [rad] | saturated updates | min body clearance [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP measured | 0 | 3/3 | 0 | 0 | 65.7 | 5.6 | 0.21 | 0 | 0.074 | 21 | 0.387 |
| midlayer_test_v1 | QP measured | 1 | 8/8 | 0 | 0 | 65.6 | 26.9 | 1.03 | 2 | 0.081 | 544 | 0.138 |
| midlayer_test_v1 | QP measured | 1.25 | 8/8 | 0 | 5 | 65.6 | 57.0 | 2.17 | 8 | 0.081 | 2564 | -1.000 |
| midlayer_gap125_v1 | QP measured | 0 | 3/3 | 0 | 0 | 66.3 | 5.0 | 0.19 | 0 | 0.071 | 5 | 0.403 |
| midlayer_gap125_v1 | QP measured | 1 | 8/8 | 0 | 0 | 66.3 | 31.0 | 1.18 | 4 | 0.080 | 790 | 0.121 |

## QP

| course | version | push [m/s²] | solves | fallbacks | tube slack solves | body slack solves | speed slack solves | max body slack [cm] | over 100 ms | worst p99 [ms] | worst [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP measured | 0 | 1973 | 0 | 0 | 0 | 0 | 0.00 | 0 | 15.7 | 29.3 |
| midlayer_test_v1 | QP measured | 1 | 5255 | 0 | 3 | 0 | 0 | 0.00 | 0 | 28.3 | 58.9 |
| midlayer_test_v1 | QP measured | 1.25 | 5255 | 1 | 116 | 68 | 120 | 13.04 | 94 | 169.7 | 923.4 |
| midlayer_gap125_v1 | QP measured | 0 | 1990 | 0 | 0 | 0 | 0 | 0.00 | 0 | 16.5 | 29.1 |
| midlayer_gap125_v1 | QP measured | 1 | 5306 | 1 | 4 | 0 | 0 | 0.00 | 2 | 33.3 | 895.6 |
