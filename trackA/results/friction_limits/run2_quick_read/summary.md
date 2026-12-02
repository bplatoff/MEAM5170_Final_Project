# Three-circle and measured-state MPC comparison (J8, J9)

Logs: `/home/jacob/quad_ws/MEAM5170_Final_Project/data/compare_midlayer/20261127_013217`. Three-circle footprint, friction cones at 0.3. `midlayer_test_v1` has 1.7 m openings and `midlayer_gap125_v1` has 1.25 m openings. Push = 1.5 s sideways force toward the nearest obstacle at each of the three obstacle groups. **Error is the distance from the planner's reference at the same time**, for every version. "Outside tube" means that error exceeded the planner's full tube (0.263 m). QP times were measured with several runs in parallel.

Code: commit `fac2b6b202` on `HEAD` (clean).

| course | version | push [m/s²] | goal | falls | runs with contact | mean time [s] | worst error [cm] | worst error / tube | runs outside tube | worst yaw error [rad] | saturated updates | min body clearance [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP carried | 1 | 1/1 | 0 | 0 | 65.9 | 15.7 | 0.60 | 0 | 0.082 | 373 | 0.252 |
| midlayer_test_v1 | QP measured | 1 | 1/1 | 0 | 0 | 65.8 | 33.3 | 1.26 | 1 | 0.085 | 510 | 0.185 |
| midlayer_test_v1 | QP carried | 1.25 | 4/4 | 0 | 0 | 65.6 | 32.2 | 1.23 | 3 | 0.121 | 2787 | 0.161 |
| midlayer_test_v1 | QP measured | 1.25 | 4/4 | 0 | 2 | 71.7 | 464.6 | 17.67 | 4 | 0.262 | 4532 | -1.000 |

## QP

| course | version | push [m/s²] | solves | fallbacks | tube slack solves | body slack solves | speed slack solves | max body slack [cm] | over 100 ms | worst p99 [ms] | worst [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP carried | 1 | 659 | 0 | 0 | 0 | 0 | 0.00 | 0 | 8.5 | 24.7 |
| midlayer_test_v1 | QP measured | 1 | 659 | 0 | 2 | 0 | 6 | 0.00 | 2 | 69.6 | 126.0 |
| midlayer_test_v1 | QP carried | 1.25 | 2625 | 0 | 0 | 0 | 0 | 0.00 | 0 | 14.3 | 30.2 |
| midlayer_test_v1 | QP measured | 1.25 | 2870 | 0 | 960 | 898 | 1221 | 369.62 | 137 | 174.2 | 462.3 |
