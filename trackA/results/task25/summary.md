# Task 2.5 calibrated baseline

The baseline uses `r0 = 0.21` in the P-norm, the `lag_inverse` velocity refit,
20 ms feedback, a measured-state QP start, the three-circle footprint and the
16-face friction constraint. The mixed course uses 1.35 m clear openings at
the entrance, mid-ramp barrier and exit.

| Velocity parameter | Value |
| --- | ---: |
| `tau_forward` (s) | 0.2003193736981653 |
| `k_forward` | 0.8210025935122667 |
| `k_forward_ramp` | 0.5378087343674192 |
| `tau_lateral` (s) | 0.3444636989155433 |
| `k_lateral` | 0.8679286431838051 |

## Validation on integration base `7b7731a`

| Closed-loop case | Goal time (s) | Planner clearance (m) | Wall or obstacle contacts | Peak disturbance (P-norm) | Disturbance / tube / yaw exceedances |
| --- | ---: | ---: | ---: | ---: | --- |
| Standalone ramp, seed 6, nominal spawn x = 0.90 m | 63.68 | 0.03426 | 0 | 0.70235 | 0 / 0 / 0 |
| Mixed course, high-friction variant, seed 2, all openings 1.35 m | 66.80 | 0.01000 | 0 | 0.69858 | 0 / 0 / 0 |

The disturbance bound was 0.71208 P-norm. The mixed-course planner used the
corridor warm start and accepted the second solve after its automatic margin
retry. Both runs used no pushes. Directly applying the refit to the existing
synthetic push cases exceeded their lateral tracking check. The Task 2.4
synthetic push tests retain their original configuration.

An earlier standalone ramp run with `r0 = 0.15` exceeded its disturbance bound
10 times. At `r0 = 0.21`, the 1.30 m mixed-course planner check did not produce a
valid route and the 1.31 m check timed out. Task 2.7 can sweep the mid-ramp gap
and assess feasible width across starts and friction draws.

## Run another baseline trial

From the repository root in the simulator environment:

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python -m trackA.sim.run_midlayer \
  --course trackC/courses/mixed_v1.yaml --gap 1.35 --variant high \
  --seed 2 --sampled-start --controller tube --push none --timeout 150 \
  --no-render --tag mixed_g135_high_seed2_refit_r021
```

`--gap` overrides only the mid-ramp opening. The fixed entrance and exit in
`mixed_v1.yaml` are 1.35 m wide. For a new trial, choose the desired seed and
variant and use a distinct tag or output directory.
