# `run()` interface check

*Dec 1, 2026. Jacob (track A). Code `c9b136e`, run from a fixed copy.*

The same job, run three ways, each in its own process: course `trackC/courses/flat_v1.yaml`, start from `sample_start` seed 0, a straight path to the goal, path follower, `perfoot` MPC, 30 s.

| Mode | How | Outcome |
|---|---|---|
| shim | Ben's `trackC.batch_sim.simulate`, unmodified (patches `spawn_with_jitter` and `make_waypoints`, holds its own build lock) | goal, 29.760 s, 14881 steps |
| new | `run(start_pose=..., path=..., mu_feet=[0.3] * 4)` | goal, 29.760 s, 14881 steps |
| prior | as new, plus `friction_map=PriorFrictionMap()` (μ_lo 0.3 at every foot, set every step) | goal, 29.760 s, 14881 steps |

**Shim vs new:** all 32 numeric log keys are identical; `base_pos` differs by 0.0. So Ben's batch runner and the new arguments drive the same simulation, and the shim can be replaced by a plain call.

**New vs prior:** all 32 numeric keys are identical. The per-foot friction path changes nothing when the map is 0.3 everywhere.

Only solve times differ. Six keys are not numbers and were not compared (course file, path kind, spawn jitter, outcome text and two wall-hit names).

**Build lock:** the shim no longer hangs. Before PR #19's fix, `run()` locked the same file as the shim and every batch job waited on itself. The Nov 27 run of this check needed a workaround for that; this run uses the shim as written.

Reproduce from the repo root, one process per mode, then compare:

```bash
for m in shim new prior compare; do python trackA/results/stage2_26/check_run_interface.py data/run_interface_check/<name> $m; done
```
