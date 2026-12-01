# Friction limits: low-level pyramid and mid-layer limits

*Nov 26, 2026. Runs done Nov 27 (see Results): the variant that met the criteria differs from the plan below (16 faces, no δ). Dec 1: Jacob chose 16 faces without δ, and Austin agreed to the uphill rule; decisions A3.5 and B4 revised in the same PR as the code (with task 2.6). Owner: Jacob. Affects Austin (uphill rule, tube) and Ben (shared low-level controller).*

## Why

1. **The low-level pyramid allows too much friction.** `create_friction_cone_constraints` in `controllers/centroidal_nmpc_nominal_1_4.py` limits the uphill and sideways foot forces separately, so diagonally it allows √2·μ (0.42 at μ = 0.3). The simulated ground is a true circle (`go2.xml` uses `cone="elliptic"`), so those forces slip. This breaks decision B4 ("feet don't slip").
2. **The mid layer's 16-sided polygons sit outside their circles.** Their faces touch the circle, so the corners allow 1.9% more.
3. **Two mid-layer limits skip the LQR reserve δ.** The overall and turn limits use μ − δ. The slope friction polygon (measured start) and the uphill limit (both start modes) use the full μ_lo. In the J9 contact runs, the QP sat at the slope limit, and with the LQR correction on top, the total command reached 3 to 5 m/s² against about 2.9 m/s² available.

## Changes

Numbers are for θ = 10°, μ_lo = 0.3, δ = 0.05.

**As merged, two rows of this plan changed**, following the Results below:
- **Low-level pyramid:** 16 faces (at least 0.981·μ = 0.294 in every direction, 17 rows per leg).
- **Slope friction polygon and uphill limit:** no δ. The radius is μ_lo·g·cos θ·cos(π/16) = 2.84 m/s², the uphill limit is 1.14 m/s², and the planner uses 0.11 g on the ramp.

The other rows are as below.

| Limit | Where | Now | New |
|---|---|---|---|
| Low-level pyramid, per foot | `create_friction_cone_constraints` | 4 faces at μ: 0.3 straight, up to 0.42 diagonal | 8 faces with corners on the circle, faces aligned with uphill and sideways: 0.277 to 0.3 (at least 0.924·μ in every direction). 9 rows per leg instead of 5 |
| Overall acceleration, 16 sides | `nominal_qp.py`, `cfg.accel_limit` | Faces at 4.41 m/s² | Faces at 4.41·cos(π/16) = 4.33 m/s² |
| Slope friction polygon (measured start only) | `nominal_qp.py`, `r_fric` rows | Radius μ_lo·g·cos θ = 2.90 m/s² | Radius (μ_lo − δ)·g·cos θ·cos(π/16) = 2.37 m/s² |
| Uphill limit (both start modes) | `cfg.uphill_limit` | (μ_lo cos θ − sin θ)·g = 1.19 m/s² | The slope polygon's uphill face: 2.37 − g sin θ = 0.67 m/s² |
| Planner acceleration limit | `planner_adapter.planner_friction` | min(μ_lo − δ, μ_lo cos θ − sin θ)·g = 1.19 m/s² | Same helper as the uphill limit, 0.67 m/s², so the reference never asks for more than the QP allows |
| Turn limit | `cfg.turn_limit` | Slab, (μ_lo − δ)·g = 2.45 m/s² | Unchanged: a slab has no corners to fit inside a circle |
| Speed polygon | `nominal_qp.py`, `r_speed` | Faces at v_max | Unchanged: not a friction limit |

What this does:
- **The low level's uphill acceleration** on the 10° ramp falls from 1.19 to 0.97 m/s². The QP asks for at most 0.67, which leaves room for the LQR.
- **The measured-start QP's sideways limit** while holding on the slope falls from about 2.4 to 1.65 m/s².
- **Today's plans should not change.** Their reference accelerations are at most 0.024 m/s², far below either planner limit. Code step 4 checks this.
- **Pyramid orientation.** With faces aligned to uphill and sideways, straight uphill gets 0.277. Rotating the pyramid to put a corner uphill would give 0.3 straight uphill, but only about 0.26 once a 1 m/s² push adds sideways demand, which is the case being fixed.

## Code steps

1. **Low level:** for each foot, 8 face rows (cos φ_k·t + sin φ_k·b − μ cos(π/8)·n)·f ≤ 0 for φ_k = kπ/4, plus the normal-force row. Upstream sizes its bounds from the arrays this function returns, and the wall rows start after `nh_upstream`, so both follow the new row count. Confirm nothing else assumes 20 rows, then regenerate the acados solvers.
2. **`controllers/test_1_4_hooks.py`:** its friction check measures max(|f_t|, |f_b|)/f_n, the old square. Check the 8 faces instead, and add a diagonal-demand case that must stay within ‖f_tan‖ ≤ μ·f_n.
3. **Mid layer:** add one helper in `config.py` for the slope radius, and use it for the slope polygon, the uphill limit and `planner_friction`. Scale the overall acceleration bound by cos(π/16).
4. **Tests:**
   - Update `test_mid_layer.py` where it assumes the old values: the uphill limit test, the slope test's `/ cos(π/16)` bound, and `polygon_corner`.
   - Add checks that every polygon corner is on or inside its circle, and that the planner limit is at most the QP's uphill limit.
   - Confirm with the plan check script that the plans are unchanged.
5. **Batch runner (`compare_midlayer.py`):**
   - Record the git commit, and whether the tree had uncommitted changes, in `manifest.json` and `summary.md`.
   - Add a seed-list option, so runs 0 and 2 below cover only the seeds that matter.
   - Do not `--resume` a batch folder from before this change. The plan cache key comes from config fields, and this change adds none, so old plans would be reused.
6. **Run every test:** mid layer (43), path follower (17), 1.4 hooks. **Commit the code before any batch.**

## Runs

All runs use the 1.7 m course unless noted, with 6 workers. Each new batch folder replans every seed before running.

| Step | What | Runs | Time | Pass |
|---|---|---|---|---|
| 0 | **Reproduction check,** before the change, on the merged world-frame branch. Both start modes: seed 6 at 1.0 m/s², and seeds 3, 4, 5 and 7 at 1.25 m/s² (every contact and every carried fall). Without the seed-list option, run seeds 3 to 7 at both pushes instead (20 runs, about 1 h) | 10 | ~30 min | Same falls and contacts as the old-frame batches, with errors within about 2 cm. If so, the Nov 24 to 26 batches are the baseline. If not, rerun the baseline pushed batch in the world frame (about 2 h) |
| 1 | **Ramp climb, no push:** `PathFollower`, carried and measured, 3 seeds each | 9 | ~30 min | All reach the goal, with times within 5% of before (42.2 s follower, 65.7 s mid layer). If not, stop: a limit is too tight |
| 2 | **Quick read:** step 0's runs with the change | 10 | ~30 min | Check contacts, falls and sideways movement toward the barrier before spending 2 h |
| 3 | **Full batch:** both start modes, seeds 0 to 7, at 1.0 and 1.25 m/s² on the 1.7 m course and 1.0 m/s² on the 1.25 m course, plus 3 no-push seeds per mode | 54 | 2 to 2.5 h | See below |

If step 2 changes the outcome, an optional repeat of it with only the low-level change (mid-layer limits as before) shows which part made the difference. It takes about 30 min.

**Report** goals, falls, runs with contact, the worst sideways movement toward the barrier, runs outside the tube, backward slides on the ramp, QP slack and solve time, low-level solve time and failures, and time to goal.

**"Improved"** means fewer runs with a contact or a fall, no new contact or fall at 1.0 m/s², and no change without pushes. With 8 seeds per case, a difference of one or two runs is noise, so weigh the sideways movement and slides as well as the counts.

Then commit the results, a results section in this plan and `docs/status.md`, and open the PR. It holds the code commit and the results commit.

## Results (Nov 27)

Every batch ran from a fixed copy of its commit; each results folder is under `trackA/results/friction_limits/`, and its `summary.md` names the commit. "Before" is the Nov 24 to 26 batches on the same seeds; step 0 showed they are a valid baseline.

| Variant (branch, commit) | Ramp climb, no push | Quick read: the 10 contact and fall runs | Full batch |
|---|---|---|---|
| Before | follower 42.2 s; mid layer worst 6.2 cm | 6/10 goals, 4 falls (carried at 1.25), 3 with contact (measured) | 4 falls, 3 with contact in 54 runs |
| **As planned:** 8 faces, δ on slope polygon and uphill limit (`trackA-friction`, `fac2b6b`) | All goals. Follower 46.2 s (+9.5%, **fails** the 5% criterion); mid layer worst 13 to 14 cm, many saturated commands | Carried: all 4 falls now reach the goal. Measured: the 3 old contacts are gone, but seeds 3 and 7 at 1.25 **back down the ramp about 2.6 m** after the barrier push (worst error 4.6 m) and a rear leg touches the left wall | Not run |
| 16 faces, δ (`trackA-friction16`, `4d433ea`) | Follower 43.9 s (+4.0%, passes); mid layer worst 7.0 / 7.2 cm | Same as 8 faces, slides included | Not run |
| **16 faces, no δ** (`trackA-friction16-nodelta`, `681654a`) | From the full batch's no-push runs (same 9 runs): follower 43.9 s (+4.0%); mid layer worst 7.0 / 5.6 cm (carried / measured), 0 / 21 saturated commands | **10/10 goals, no contact, no fall**; slides gone (35 and 27 cm) | **66/66 goals, no fall, no contact** |
| 8 faces, no δ (`trackA-friction-nodelta`, `4b9eafc`) | Not run | Not run | Not run |

**Full batch, 16 faces without δ** (`full_batch_16f_nodelta/comparison.md`):
- **Safety improved.** No falls (carried at 1.25 m/s² fell in 4/8 before) and no run with contact (3 before). The worst body clearance with pushes is 12.4 cm (before: contact). There are no low-level solve failures, before or after.
- **Tracking got worse under pushes.** Without pushes, the worst error rises about 1 cm (6.2 → 7.0 cm carried, 4.6 → 5.6 cm measured), and time to goal is unchanged. With pushes, the median worst error rises 2 to 10 cm. QP measured at 1.25 m/s² leaves the tube on 7 of 8 seeds (4 before), but it stays clear of the barriers (median clearance 0.256 → 0.175 m). A weaker push is absorbed with less sideways force, so it moves the robot further, but no longer into the barrier.
- **QP time.** With 6 runs in parallel, measured at 1.25 m/s² still has 33 solves over 100 ms (worst 208 ms, before 387 ms). Speed and tube slack fell from 250 to 105 solves.

**What the runs show:**
1. **δ on the uphill limit causes the slides.** With δ, the uphill limit is 0.67 m/s². After a barrier push the robot slips back, and each measured-start solve begins from the negative velocity, so the QP can only climb out at 0.67 m/s² and the command stays negative for seconds. Without δ (1.14 m/s²), the same seeds' worst errors are 35 and 27 cm. The face count does not matter here: 8 and 16 faces slid the same way.
2. **8 faces cost too much uphill friction for the climb.** They give 0.277 straight uphill (16 faces give 0.294), and the follower's climb slowed by 9.5%.
3. **A weakness remains in measured start.** When acceleration-limited, it still echoes the measured velocity. A stronger push or a lower μ could bring the slides back. Possible fixes: no backward command on the ramp (v_cmd,x ≥ 0 there), or anchoring the command to the reference velocity instead of v_meas while the QP is at a limit.

**Deviation from the plan:** the full batch ran on 16 faces without δ, not the approved 8 faces with δ, because the approved variant failed the ramp-climb criterion and created the slides. This needs Jacob's OK before the PR. The approved variant's runs are committed for comparison.

## Push margin (measured start): tried, rejected

**Result (Nov 27, `bb5bb11`, `trackA/results/friction_limits/push_margin_measured/comparison.md`):** the margin makes pushed runs worse. On the 16-face, no-δ variant, it was implemented as a sideways-only cap on the slope: |a_y| ≤ 1.776 m/s² at 10°, with the uphill face untouched.
- **At 1.25 m/s²:** 5 of 8 runs have contact (before: none), 3 of them with the body against the barrier. The median clearance falls from 0.175 to 0.004 m.
- **At 1.0 m/s²:** more runs leave the tube (0 → 2 on the 1.7 m course, 0 → 4 on the 1.25 m course), and the worst clearance falls by about 0.1 m.
- **Without pushes:** nothing changes.

**Why it fails:** the QP's sideways acceleration is what fights the push. Capping it makes the robot give way sooner, and the low level's friction pyramid already keeps the forces it delivers feasible. Not merged. The code stays on branch `trackA-friction16-nodelta-margin` for reference.

The plan as written before the run:

- **Reserve a margin m of the slope polygon's sideways reach** for disturbances, starting with m = 0.5 m/s². Shrinking the whole polygon does not work: its uphill face (0.67 m/s²) would turn negative for m > 0.67 and force the robot downhill.
- **Why 0.5:** after this plan, the low level can give about 2.1 to 2.35 m/s² sideways while holding on the slope. A 1.0 m/s² push leaves 1.1 to 1.35, and the QP plans with 1.65, so m = 0.5 brings the QP to 1.15.
- **The real push is unknown,** so m is a fixed reserve like δ. It mainly affects measured start: the carried QP's limits rarely bind, and its LQR has no friction limit.
- **Runs:** step 2's quick read, then the full pushed batch for measured start only, about 1 h.

## Team decisions (settled Dec 1)

Outcome: 16-face pyramid (B4 revised); uphill rule (μ_lo cos θ cos(π/16) − sin θ)·g with no δ (A3.5 revised, agreed with Austin); tube kept sized for μ_lo = 0.3 (no change). The notes below are what was asked before the runs.

1. **Uphill rule (Austin).** Decision A3.5 and `docs/plan.md` set a_up ≤ (μ_lo cos θ − sin θ)·g, and Austin's TODO 8 adds it to the planner. This plan added δ, giving 0.67 m/s² at 10°, but the runs argue against it (Results, point 1). **Without δ, the rule stays A3.5**, apart from the 16-gon factor: μ_lo·g cos θ·cos(π/16) − g sin θ = 1.14 m/s² instead of 1.19, so the polygon never exceeds the circle. That factor is still a small change to a closed decision, so record it in the sheet and in `docs/decisions.md`. Both controllers should follow the same rule.
2. **Tube size (Austin, task 2.2).** The tube assumes the low level delivers μ_lo = 0.3 in every direction. The tube is linear in the shortfall μ_plan − μ_lo, so sizing it for the pyramid's guarantee gives the following:
   - **8 faces** (guarantee 0.277): the tube grows from 26.3 to 29.3 cm, and the smallest passable opening rises to roughly 1.12 m, so 1.1 m no longer passes.
   - **16 faces** (guarantee 0.294): the tube grows to 27.1 cm, and the opening rises by about 1.6 cm, still under 1.1 m.

   Recommendation: keep 0.3 for M2, record the gap, and let task 2.5's measured drift decide.
3. **Shared low level (Ben).** The path follower and Ben's batch runner use the same low-level controller, so their results change too. Ben's ramp test stalled at μ = 0.2. With 16 faces the follower's 10° climb at 0.3 is 4% slower (8 faces: 9.5%).

In the PR, update `docs/decisions.md` (a new entry for the pyramid's face count, the uphill rule and the tube choice), `docs/plan.md` (the uphill rule and the wording of B4) and `docs/status.md`.
