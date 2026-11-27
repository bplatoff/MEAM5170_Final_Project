# Push margin (measured start) against 16 faces without δ

Code: `bb5bb11` on `trackA-friction16-nodelta-margin`, which is `681654a` plus a sideways-only cap on the slope in the measured-start QP: |a_y| ≤ 1.776 m/s² at 10° (what the inscribed slope polygon leaves while holding position, minus 0.5 m/s²). The uphill face is untouched. Measured start only, same jobs and seeds as the measured rows of `full_batch_16f_nodelta`. Each cell is 16 faces without δ → with the margin. Made with `python trackA/results/friction_limits/compare_batches.py trackA/results/friction_limits/push_margin_measured/runs.csv trackA/results/friction_limits/full_batch_16f_nodelta/runs.csv`. `midlayer_gap125_v1` rows are the narrow_* jobs.

The batch ran in two parts on the same commit: 25 runs, then the 5 missing `narrow_tube-measured_p100_s03` to `s07` with `--resume` after a VM restart.

| course | version | push [m/s²] | seeds | goals | falls | runs with contact | runs outside tube | worst error [cm] | median worst error [cm] | mean time to goal [s] |
|---|---|---|---|---|---|---|---|---|---|---|
| midlayer_test_v1 | QP measured | 0 | 0,1,2 | 3/3 → 3/3 | 0 → 0 | 0 → 0 | 0 → 0 | 5.6 → 5.6 | 5.4 → 5.4 | 65.7 → 65.7 |
| midlayer_test_v1 | QP measured | 1 | 0,1,2,3,4,5,6,7 | 8/8 → 8/8 | 0 → 0 | 0 → 0 | 0 → 2 | 19.7 → 26.9 | 14.8 → 18.2 | 65.6 → 65.6 |
| midlayer_test_v1 | QP measured | 1.25 | 0,1,2,3,4,5,6,7 | 8/8 → 8/8 | 0 → 0 | 0 → 5 | 7 → 8 | 60.2 → 57.0 | 31.3 → 40.4 | 65.6 → 65.6 |
| midlayer_gap125_v1 | QP measured | 0 | 0,1,2 | 3/3 → 3/3 | 0 → 0 | 0 → 0 | 0 → 0 | 5.0 → 5.0 | 4.9 → 4.9 | 66.3 → 66.3 |
| midlayer_gap125_v1 | QP measured | 1 | 0,1,2,3,4,5,6,7 | 8/8 → 8/8 | 0 → 0 | 0 → 0 | 0 → 4 | 23.1 → 31.0 | 21.9 → 25.9 | 66.3 → 66.3 |

## Minimum body clearance [m], worst run and median run

| course | push [m/s²] | worst | median |
|---|---|---|---|
| midlayer_test_v1 | 0 | 0.387 → 0.387 | 0.388 → 0.388 |
| midlayer_test_v1 | 1 | 0.237 → 0.138 | 0.293 → 0.271 |
| midlayer_test_v1 | 1.25 | 0.124 → contact | 0.175 → 0.004 |
| midlayer_gap125_v1 | 0 | 0.403 → 0.403 | 0.406 → 0.406 |
| midlayer_gap125_v1 | 1 | 0.230 → 0.121 | 0.241 → 0.183 |
