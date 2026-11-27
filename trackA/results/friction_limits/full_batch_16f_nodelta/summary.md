# Three-circle and measured-state MPC comparison (J8, J9)

Logs: `/home/jacob/quad_ws/MEAM5170_Final_Project/data/compare_midlayer/20261127_025941`. Three-circle footprint, friction cones at 0.3. `midlayer_test_v1` has 1.7 m openings and `midlayer_gap125_v1` has 1.25 m openings. Push = 1.5 s sideways force toward the nearest obstacle at each of the three obstacle groups. **Error is the distance from the planner's reference at the same time**, for every version. "Outside tube" means that error exceeded the planner's full tube (0.263 m). QP times were measured with several runs in parallel.

Code: commit `681654ad3e` on `trackA-friction16-nodelta` (clean).

| course | version | push [m/s²] | goal | falls | runs with contact | mean time [s] | worst error [cm] | worst error / tube | runs outside tube | worst yaw error [rad] | saturated updates | min body clearance [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | follower | 0 | 3/3 | 0 | 0 | 43.9 | n/a | n/a | n/a | n/a | n/a | 0.408 |
| midlayer_test_v1 | lqr | 0 | 3/3 | 0 | 0 | 65.7 | 7.0 | 0.27 | 0 | 0.074 | 0 | 0.389 |
| midlayer_test_v1 | QP carried | 0 | 3/3 | 0 | 0 | 65.7 | 7.0 | 0.27 | 0 | 0.074 | 0 | 0.389 |
| midlayer_test_v1 | QP measured | 0 | 3/3 | 0 | 0 | 65.7 | 5.6 | 0.21 | 0 | 0.074 | 21 | 0.387 |
| midlayer_test_v1 | QP carried | 1 | 8/8 | 0 | 0 | 65.7 | 15.3 | 0.58 | 0 | 0.078 | 534 | 0.253 |
| midlayer_test_v1 | QP measured | 1 | 8/8 | 0 | 0 | 65.6 | 19.7 | 0.75 | 0 | 0.081 | 716 | 0.237 |
| midlayer_test_v1 | QP carried | 1.25 | 8/8 | 0 | 0 | 65.7 | 31.5 | 1.20 | 4 | 0.110 | 1371 | 0.144 |
| midlayer_test_v1 | QP measured | 1.25 | 8/8 | 0 | 0 | 65.6 | 60.2 | 2.29 | 7 | 0.081 | 2601 | 0.124 |
| midlayer_gap125_v1 | QP carried | 0 | 3/3 | 0 | 0 | 66.3 | 6.7 | 0.25 | 0 | 0.072 | 0 | 0.407 |
| midlayer_gap125_v1 | QP measured | 0 | 3/3 | 0 | 0 | 66.3 | 5.0 | 0.19 | 0 | 0.071 | 5 | 0.403 |
| midlayer_gap125_v1 | QP carried | 1 | 8/8 | 0 | 0 | 66.3 | 15.4 | 0.58 | 0 | 0.076 | 413 | 0.272 |
| midlayer_gap125_v1 | QP measured | 1 | 8/8 | 0 | 0 | 66.3 | 23.1 | 0.88 | 0 | 0.080 | 871 | 0.230 |

## QP

| course | version | push [m/s²] | solves | fallbacks | tube slack solves | body slack solves | speed slack solves | max body slack [cm] | over 100 ms | worst p99 [ms] | worst [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP carried | 0 | 1973 | 0 | 0 | 0 | 0 | 0.00 | 0 | 9.6 | 26.0 |
| midlayer_test_v1 | QP measured | 0 | 1973 | 0 | 0 | 0 | 0 | 0.00 | 0 | 12.6 | 23.3 |
| midlayer_test_v1 | QP carried | 1 | 5257 | 0 | 0 | 0 | 0 | 0.00 | 0 | 20.4 | 39.2 |
| midlayer_test_v1 | QP measured | 1 | 5255 | 0 | 0 | 0 | 0 | 0.00 | 0 | 16.1 | 27.8 |
| midlayer_test_v1 | QP carried | 1.25 | 5257 | 0 | 0 | 0 | 0 | 0.00 | 0 | 27.5 | 34.5 |
| midlayer_test_v1 | QP measured | 1.25 | 5255 | 0 | 36 | 0 | 69 | 0.00 | 33 | 117.4 | 207.6 |
| midlayer_gap125_v1 | QP carried | 0 | 1990 | 0 | 0 | 0 | 0 | 0.00 | 0 | 12.6 | 20.5 |
| midlayer_gap125_v1 | QP measured | 0 | 1990 | 0 | 0 | 0 | 0 | 0.00 | 0 | 16.3 | 98.0 |
| midlayer_gap125_v1 | QP carried | 1 | 5306 | 0 | 0 | 0 | 0 | 0.00 | 1 | 18.6 | 169.1 |
| midlayer_gap125_v1 | QP measured | 1 | 5306 | 0 | 0 | 0 | 0 | 0.00 | 0 | 21.6 | 53.0 |
