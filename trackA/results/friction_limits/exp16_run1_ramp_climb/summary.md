# Three-circle and measured-state MPC comparison (J8, J9)

Logs: `/home/jacob/quad_ws/MEAM5170_Final_Project/data/compare_midlayer/20261127_015849`. Three-circle footprint, friction cones at 0.3. `midlayer_test_v1` has 1.7 m openings and `midlayer_gap125_v1` has 1.25 m openings. Push = 1.5 s sideways force toward the nearest obstacle at each of the three obstacle groups. **Error is the distance from the planner's reference at the same time**, for every version. "Outside tube" means that error exceeded the planner's full tube (0.263 m). QP times were measured with several runs in parallel.

Code: commit `4d433ea42f` on `trackA-friction16` (clean).

| course | version | push [m/s²] | goal | falls | runs with contact | mean time [s] | worst error [cm] | worst error / tube | runs outside tube | worst yaw error [rad] | saturated updates | min body clearance [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | follower | 0 | 3/3 | 0 | 0 | 43.9 | n/a | n/a | n/a | n/a | n/a | 0.408 |
| midlayer_test_v1 | QP carried | 0 | 3/3 | 0 | 0 | 65.7 | 7.0 | 0.27 | 0 | 0.074 | 0 | 0.389 |
| midlayer_test_v1 | QP measured | 0 | 3/3 | 0 | 0 | 65.7 | 7.2 | 0.27 | 0 | 0.075 | 107 | 0.387 |

## QP

| course | version | push [m/s²] | solves | fallbacks | tube slack solves | body slack solves | speed slack solves | max body slack [cm] | over 100 ms | worst p99 [ms] | worst [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP carried | 0 | 1973 | 0 | 0 | 0 | 0 | 0.00 | 0 | 9.0 | 18.2 |
| midlayer_test_v1 | QP measured | 0 | 1973 | 0 | 0 | 0 | 0 | 0.00 | 0 | 11.8 | 19.2 |
