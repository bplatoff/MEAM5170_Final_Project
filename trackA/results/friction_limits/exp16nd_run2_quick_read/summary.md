# Three-circle and measured-state MPC comparison (J8, J9)

Logs: `/home/jacob/quad_ws/MEAM5170_Final_Project/data/compare_midlayer/20261127_023815`. Three-circle footprint, friction cones at 0.3. `midlayer_test_v1` has 1.7 m openings and `midlayer_gap125_v1` has 1.25 m openings. Push = 1.5 s sideways force toward the nearest obstacle at each of the three obstacle groups. **Error is the distance from the planner's reference at the same time**, for every version. "Outside tube" means that error exceeded the planner's full tube (0.263 m). QP times were measured with several runs in parallel.

Code: commit `681654ad3e` on `trackA-friction16-nodelta` (clean).

| course | version | push [m/s²] | goal | falls | runs with contact | mean time [s] | worst error [cm] | worst error / tube | runs outside tube | worst yaw error [rad] | saturated updates | min body clearance [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP carried | 1 | 1/1 | 0 | 0 | 65.9 | 15.3 | 0.58 | 0 | 0.077 | 69 | 0.255 |
| midlayer_test_v1 | QP measured | 1 | 1/1 | 0 | 0 | 65.8 | 18.6 | 0.71 | 0 | 0.076 | 119 | 0.244 |
| midlayer_test_v1 | QP carried | 1.25 | 4/4 | 0 | 0 | 65.6 | 31.5 | 1.20 | 3 | 0.110 | 779 | 0.144 |
| midlayer_test_v1 | QP measured | 1.25 | 4/4 | 0 | 0 | 65.6 | 60.2 | 2.29 | 4 | 0.081 | 1762 | 0.127 |

## QP

| course | version | push [m/s²] | solves | fallbacks | tube slack solves | body slack solves | speed slack solves | max body slack [cm] | over 100 ms | worst p99 [ms] | worst [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP carried | 1 | 659 | 0 | 0 | 0 | 0 | 0.00 | 0 | 8.4 | 13.1 |
| midlayer_test_v1 | QP measured | 1 | 659 | 0 | 0 | 0 | 0 | 0.00 | 0 | 15.7 | 27.1 |
| midlayer_test_v1 | QP carried | 1.25 | 2625 | 0 | 0 | 0 | 0 | 0.00 | 0 | 11.8 | 34.5 |
| midlayer_test_v1 | QP measured | 1.25 | 2623 | 0 | 34 | 0 | 69 | 0.00 | 22 | 113.3 | 147.1 |
