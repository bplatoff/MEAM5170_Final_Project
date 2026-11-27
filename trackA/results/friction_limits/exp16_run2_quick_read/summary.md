# Three-circle and measured-state MPC comparison (J8, J9)

Logs: `/home/jacob/quad_ws/MEAM5170_Final_Project/data/compare_midlayer/20261127_021438`. Three-circle footprint, friction cones at 0.3. `midlayer_test_v1` has 1.7 m openings and `midlayer_gap125_v1` has 1.25 m openings. Push = 1.5 s sideways force toward the nearest obstacle at each of the three obstacle groups. **Error is the distance from the planner's reference at the same time**, for every version. "Outside tube" means that error exceeded the planner's full tube (0.263 m). QP times were measured with several runs in parallel.

Code: commit `4d433ea42f` on `trackA-friction16` (clean).

| course | version | push [m/s²] | goal | falls | runs with contact | mean time [s] | worst error [cm] | worst error / tube | runs outside tube | worst yaw error [rad] | saturated updates | min body clearance [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP carried | 1 | 1/1 | 0 | 0 | 65.9 | 15.3 | 0.58 | 0 | 0.077 | 69 | 0.255 |
| midlayer_test_v1 | QP measured | 1 | 1/1 | 0 | 0 | 65.8 | 29.3 | 1.11 | 1 | 0.077 | 199 | 0.185 |
| midlayer_test_v1 | QP carried | 1.25 | 4/4 | 0 | 0 | 65.6 | 31.5 | 1.20 | 3 | 0.110 | 779 | 0.144 |
| midlayer_test_v1 | QP measured | 1.25 | 4/4 | 0 | 1 | 70.3 | 461.5 | 17.56 | 4 | 0.232 | 4786 | -1.000 |

## QP

| course | version | push [m/s²] | solves | fallbacks | tube slack solves | body slack solves | speed slack solves | max body slack [cm] | over 100 ms | worst p99 [ms] | worst [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP carried | 1 | 659 | 0 | 0 | 0 | 0 | 0.00 | 0 | 8.3 | 15.2 |
| midlayer_test_v1 | QP measured | 1 | 659 | 0 | 0 | 0 | 0 | 0.00 | 1 | 43.0 | 101.0 |
| midlayer_test_v1 | QP carried | 1.25 | 2625 | 0 | 0 | 0 | 0 | 0.00 | 0 | 9.8 | 17.9 |
| midlayer_test_v1 | QP measured | 1.25 | 2814 | 1 | 893 | 836 | 967 | 360.83 | 158 | 182.2 | 647.9 |
