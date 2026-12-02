# Task 2.5 robust baseline

Austin's proposed baseline for team review is `r0 = 0.21` in the P-norm and a
1.30 m clear width for the mixed-course openings, using the `lag_inverse`
velocity refit. Task 2.5 closeout is in progress.

| Option | `r0` (P-norm) | Clear width | Evidence available |
| --- | ---: | ---: | --- |
| Proposed baseline | 0.21 | 1.30 m | Zero exceedances reported in the project discussion. The artifacts for this setting still need to be linked here. |
| Tighter candidate | 0.15 | 1.25 m | Offline replay had zero disturbance and full-state tube exceedances across six mixed-course logs collected at a 1.10 m gap. A separate closed-loop ramp check had 10 disturbance exceedances. |

The narrower candidate's shifted-spawn ramp check used seed 6 and started at a
nominal x of 0.90 m. It reached the goal in 63.68 s with zero wall-contact steps,
full-state tube exceedances, or yaw exceedances. The one-step disturbance peaked
at 0.70234 P-norm against a 0.65208 bound. The ramp check used a standalone course
and the 1.25 m width was the associated mixed-course proposal.

The Task 2.5 closeout proposal identifies `7b7731a` (`trackA-2-6`) as the
integration base for the evidence. The proposal's test setup used 20 ms feedback,
measured-state QP starts, a three-circle footprint, an inscribed 16-face friction
constraint, and no pushes.

For closeout, attach the evidence for the final settings, including a
three-circle plan through all three 1.30 m openings at the recorded mixed-course
high-variant seed 2 start with nonnegative inflated clearance, and a closed-loop
ramp seed 6 result showing goal completion and zero wall contact, disturbance,
full-state tube, and yaw exceedances. Record the committed configuration used by
those checks. Task 2.7 will measure pass rates across gap widths and seeds.
