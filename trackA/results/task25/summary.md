# Task 2.5 calibrated baseline and carried-QP revalidation

The Phase 2 candidate uses nominal friction in the global planner and mid-layer
QP, lower-bound friction at the feet, and the existing disturbance tube.
The no-push baseline uses carried QP starts, continuous nominal propagation,
20 ms LQR feedback, the three-circle footprint, the `lag_inverse` velocity
refit and the 16-face per-foot friction constraints. The new architecture was
revalidated on Dec 2, 2026, using `master` at `73038d4` plus the controller and
analyzer changes in this PR.

| Parameter | Value |
| --- | ---: |
| `mu_plan` | 0.5 |
| `mu_lo` | 0.3 |
| `delta` | 0.05 |
| `r0` (P-norm) | 0.21 |
| `r_w` (P-norm) | 0.712084 |
| Global tube radius (m) | 0.372855 |
| Global planning acceleration limit (m/s²) | 4.4145 |
| Global ramp reference speed (m/s) | 0.18 |
| `tau_forward` (s) | 0.2003193736981653 |
| `k_forward` | 0.8210025935122667 |
| `k_forward_ramp` | 0.5378087343674192 |
| `tau_lateral` (s) | 0.3444636989155433 |
| `k_lateral` | 0.8679286431838051 |

The global planner and general QP acceleration and turning limits use
`(mu_plan - delta) * g`. Both QP modes use the coupled nominal slope-friction
polygon at `mu_plan`; the low-level cones and the friction shortfall in the
tube use `mu_lo`. Carried mode continues propagating its nominal state when the
global reference reaches the goal. Measured QP starts remain selectable.
The mixed course uses 1.35 m clear openings at the entrance, mid-ramp barrier
and exit. This is the validated baseline width for the tested case; the minimum
feasible width across seeds remains a Task 2.7 result.

## Closed-loop validation, carried QP

| Case | Goal time (s) | Inflated planner clearance (m) | Wall or obstacle contacts | Peak disturbance (P-norm) | Disturbance / tube / yaw exceedances |
| --- | ---: | ---: | ---: | ---: | --- |
| Standalone ramp, seed 6, nominal spawn x = 0.90 m | 63.688 | 0.034261 | 0 | 0.655542 | 0 / 0 / 0 |
| Mixed course, high-friction variant, seed 2, all openings 1.35 m | 66.798 | 0.010004 | 0 | 0.644490 | 0 / 0 / 0 |

| Additional metric | Ramp | Mixed |
| --- | ---: | ---: |
| Completed 20 ms feedback intervals | 3184 | 3339 |
| QP fallbacks / overruns / slack solves | 0 / 0 / 0 | 0 / 0 / 0 |
| Low-level failed solves | 0 | 0 |
| QP resets | 0 | 0 |
| Saturated feedback intervals | 0 | 0 |
| Maximum horizontal tracking error (m) | 0.014277 | 0.014098 |
| Maximum global position tube utilization | 3.83% | 3.78% |
| Maximum local P-norm tube utilization at completed intervals | 6.46% | 6.36% |
| Maximum yaw error (rad) | 0.028881 | 0.044952 |
| Peak disturbance location, x (m) | 3.030671 | 3.014791 |
| Peak disturbance time, interval start (s) | 17.442 | 12.802 |
| Commanded stance samples near friction pyramid limit | 42.66% | 43.60% |
| Commanded stance samples above mu_lo | 0% | 0% |
| Feedback intervals overlapping force-driven slip windows | 0 | 4 |

Both runs reached the goal without artificial pushes, contacts, or bound
exceedances. Both disturbance peaks occurred just after the ramp entrance at
x = 3.0 m. The mixed planner succeeded on its second attempt. The disturbance
bound was satisfied with 7.94% margin on the ramp and 9.49% on the mixed course.
The frequent use of the foot friction limits and the low global position tube
utilization are relevant observations for the final report.

The shortened ramp smoke test (seed 6, x = 2.0 m to 4.5 m) also reached the goal
with zero contacts, resets, QP fallbacks, slack or saturation. Its peak
one-step disturbance was 0.606764, with no disturbance, tube or yaw exceedances.
All 84 targeted unit tests passed in the project environment.

## Previous calibration evidence

The measured-QP calibration merged in PR #22 used integration base `7b7731a`
and the same refit and r0. The two no-push cases passed under the previous
lower-friction upper-layer constraints:

| Case | Goal time (s) | Planner clearance (m) | Peak disturbance (P-norm) | Saturated feedback intervals |
| --- | ---: | ---: | ---: | ---: |
| Standalone ramp, seed 6, nominal spawn x = 0.90 m | 63.68 | 0.03426 | 0.702345 | 594 |
| Mixed course, high-friction variant, seed 2, 1.35 m | 66.80 | 0.01000 | 0.698583 | 35 |

Both previous runs had zero contacts and zero disturbance, tube and yaw
exceedances. Earlier trials at r0 = 0.15 had 10 one-step disturbance
exceedances on the standalone ramp. The 1.30 m mixed-course planner check at
r0 = 0.21 did not produce a valid route, and the 1.31 m check timed out under
that earlier configuration. The velocity refit has not been validated for
artificial pushes; the Task 2.4 synthetic push tests use their original velocity
calibration. The revised no-push controller has not been validated across the
Task 2.7 seed and gap sweep yet.

## Reproduce

From the repository root in the simulator environment, the following command
runs the mixed-course validation with the calibrated defaults:

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python -m trackA.sim.run_midlayer \
  --course trackC/courses/mixed_v1.yaml --gap 1.35 --variant high \
  --seed 2 --sampled-start --controller tube --qp-start carried \
  --push none --timeout 150 --no-render \
  --log-dir data/run_midlayer/task25_carried_v2 --tag mixed_high_seed2 \
  --json data/run_midlayer/task25_carried_v2/mixed_run.json
```

`--gap` overrides only the mid-ramp opening. The fixed entrance and exit
openings in `mixed_v1.yaml` are 1.35 m wide. For the standalone ramp validation,
copy `trackC/courses/ramp_v1.yaml` to a file in the log directory, set the
course name to `ramp_v1_task25_spawn090` and set `course.start[0]` to `0.90`.
Use that copy with `--seed 6 --controller tube --qp-start carried --push none
--timeout 120 --no-render` and tag `ramp_seed6` in the same log directory.

```bash
python -m unittest trackA.mid_layer.test_mid_layer \
  trackA.sim.test_analyze_task25 trackC.test_course_spec trackC.test_batch

python -m trackA.sim.analyze_task25 \
  data/run_midlayer/task25_carried_v2/mixed_high_seed2.npz \
  --qp-start carried --r0 0.21
```

Raw logs and interval CSVs belong with the simulation results. The recorded
settings and results in this file support team review of the candidate revision
of A3.5/A5 and the carried-QP default, while B2 and B4 retain their nominal and
lower-bound friction roles.
