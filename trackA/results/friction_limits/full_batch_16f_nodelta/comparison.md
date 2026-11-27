# Full batch, 16 faces without δ, against the Nov 24–26 baseline

Code: `681654ad3e` on `trackA-friction16-nodelta` (16-face low-level pyramid, 16-gon mid-layer polygons, no δ on the slope polygon or uphill limit). Same seeds as the baseline (`mid_layer_j9_friction`, `mid_layer_j9_friction_fresh`); each cell is before → after. Made with `python trackA/results/friction_limits/compare_batches.py trackA/results/friction_limits/full_batch_16f_nodelta/runs.csv`. `midlayer_gap125_v1` rows are the narrow_* jobs.

| course | version | push [m/s²] | seeds | goals | falls | runs with contact | runs outside tube | worst error [cm] | median worst error [cm] | mean time to goal [s] |
|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | follower | 0 | 0,1,2 | 3/3 → 3/3 | 0 → 0 | 0 → 0 | 0 → 0 | n/a → n/a | n/a → n/a | 42.2 → 43.9 |
| midlayer_test_v1 | lqr | 0 | 0,1,2 | 3/3 → 3/3 | 0 → 0 | 0 → 0 | 0 → 0 | 6.2 → 7.0 | 5.8 → 6.6 | 65.7 → 65.7 |
| midlayer_test_v1 | QP carried | 0 | 0,1,2 | 3/3 → 3/3 | 0 → 0 | 0 → 0 | 0 → 0 | 6.2 → 7.0 | 5.8 → 6.6 | 65.7 → 65.7 |
| midlayer_test_v1 | QP measured | 0 | 0,1,2 | 3/3 → 3/3 | 0 → 0 | 0 → 0 | 0 → 0 | 4.6 → 5.6 | 4.4 → 5.4 | 65.7 → 65.7 |
| midlayer_test_v1 | QP carried | 1 | 0,1,2,3,4,5,6,7 | 8/8 → 8/8 | 0 → 0 | 0 → 0 | 0 → 0 | 11.0 → 15.3 | 10.7 → 15.2 | 65.7 → 65.7 |
| midlayer_test_v1 | QP measured | 1 | 0,1,2,3,4,5,6,7 | 8/8 → 8/8 | 0 → 0 | 1 → 0 | 1 → 0 | 75.0 → 19.7 | 12.7 → 14.8 | 65.6 → 65.6 |
| midlayer_test_v1 | QP carried | 1.25 | 0,1,2,3,4,5,6,7 | 4/8 → 8/8 | 4 → 0 | 0 → 0 | 7 → 4 | 57.9 → 31.5 | 34.4 → 23.9 | 65.8 → 65.7 |
| midlayer_test_v1 | QP measured | 1.25 | 0,1,2,3,4,5,6,7 | 8/8 → 8/8 | 0 → 0 | 2 → 0 | 4 → 7 | 64.0 → 60.2 | 21.6 → 31.3 | 65.6 → 65.6 |
| midlayer_gap125_v1 | QP carried | 0 | 0,1,2 | 3/3 → 3/3 | 0 → 0 | 0 → 0 | 0 → 0 | 5.8 → 6.7 | 5.3 → 6.3 | 66.3 → 66.3 |
| midlayer_gap125_v1 | QP carried | 1 | 0,1,2,3,4,5,6,7 | 8/8 → 8/8 | 0 → 0 | 0 → 0 | 0 → 0 | 23.6 → 15.4 | 10.9 → 15.1 | 66.3 → 66.3 |
| midlayer_gap125_v1 | QP measured | 1 | 0,1,2,3,4,5,6,7 | 8/8 → 8/8 | 0 → 0 | 0 → 0 | 0 → 0 | 22.0 → 23.1 | 19.7 → 21.9 | 66.3 → 66.3 |


Seeds 0–2 of QP measured on `midlayer_gap125_v1` without push have no baseline row (3/3 goals, 0 contact, worst 5.0 cm).

## Minimum body clearance [m], worst run and median run

| course | version | push [m/s²] | worst | median |
|---|---|---|---|---|
| midlayer_test_v1 | follower | 0 | 0.406 → 0.408 | 0.409 → 0.411 |
| midlayer_test_v1 | lqr | 0 | 0.390 → 0.389 | 0.391 → 0.391 |
| midlayer_test_v1 | QP carried | 0 | 0.390 → 0.389 | 0.391 → 0.391 |
| midlayer_test_v1 | QP measured | 0 | 0.388 → 0.387 | 0.389 → 0.388 |
| midlayer_test_v1 | QP carried | 1 | 0.297 → 0.253 | 0.301 → 0.257 |
| midlayer_test_v1 | QP measured | 1 | 0.098 → 0.237 | 0.313 → 0.293 |
| midlayer_test_v1 | QP carried | 1.25 | 0.065 → 0.144 | 0.174 → 0.200 |
| midlayer_test_v1 | QP measured | 1.25 | contact → 0.124 | 0.256 → 0.175 |
| midlayer_gap125_v1 | QP carried | 0 | 0.408 → 0.407 | 0.410 → 0.410 |
| midlayer_gap125_v1 | QP carried | 1 | 0.302 → 0.272 | 0.320 → 0.285 |
| midlayer_gap125_v1 | QP measured | 1 | 0.248 → 0.230 | 0.267 → 0.241 |
