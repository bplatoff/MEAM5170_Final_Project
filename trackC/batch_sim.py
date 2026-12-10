"""Run one batch job in its own process: simulate, then compute and save the metrics.

    python -m trackC.batch_sim <run folder>/jobs/<job id>.json

Called by trackC.batch, one process per job, so a crashed or hung simulation never takes the sweep down. Two kinds
of job, set by the controller's `follower` in trackC.batch.CONTROLLERS:

  path      robust_follower (and the retired nominal): the PathFollower on the path planned in the batch's planning phase
  midlayer  robust: the mid-layer tube MPC (QP + LQR, Jacob's task 2.4) on a plan from
            trackA.mid_layer.planner_adapter, made here from the spawn pose. Same settings as
            `python -m trackA.sim.run_midlayer --controller tube --sampled-start` (Jacob's stage 2.6 runs). The plan's
            reference and tube are saved next to the log for the poster figures.
            nominal_mpc: the same with the job's use_tube = False (no plan inflation or QP tightening by the tube).
            nominal: as nominal_mpc with cones at 0.5. margin10 / margin20: nominal_mpc with a larger r_safety_three.
            A job's v_cap sets the speed limits (see midlayer_config). Every foot's cone uses the job's cone_mu.
            Its tube metrics are measured against the tube robust would have planned with, not its own zero tube.

Both call trackA.sim.run_waypoints.run() with the job's start pose; run() holds its own build lock while the scene and
acados solvers are built, so parallel jobs are safe.
"""
import json
import sys
import traceback
from dataclasses import replace
from pathlib import Path

import numpy as np
import yaml

from trackC.metrics import no_plan_metrics, run_metrics, tube_metrics

JOB_KEYS = ("id", "controller", "variant", "gap", "seed", "cone_mu", "tube_margin", "time_weight", "use_tube", "v_cap",
            "r_safety_three")
SAMPLE_EVERY = 10           # drift metrics every 10th log row (50 Hz at the 500 Hz simulation)
MOVING_SPEED = 0.05         # [m/s] rows slower than this do not count toward the achieved speed
DISTURBANCE_TOLERANCE = 0.01  # share of feedback intervals whose disturbance may exceed r_w and still be "inside"
PLAN_SAMPLE_DT = 0.05       # [s] spacing of the saved planned path (the planner's knots are 0.4 s apart)


def start_pose(job):
    p = job["start_pose"]
    return float(p["x"]), float(p["y"]), float(p["yaw"])


def simulate_path(job: dict):
    from trackA.sim.run_waypoints import run
    plan_xy = np.load(job["plan_file"])["xy"]
    summary = run(job["course_file"], path=plan_xy, start_pose=start_pose(job), v_ref=job["v_ref"],
                  timeout=job["timeout"], render=False, log_dir=job["log_dir"], plot=False, mpc_kind="perfoot",
                  mu_feet=[job["cone_mu"]] * 4, tag=job["id"])
    return summary, {}


def save_plan(plan, cfg, path: Path):
    """The plan's reference sampled every PLAN_SAMPLE_DT, its knots, and the tube it was inflated by."""
    ref = plan.reference
    ts = np.arange(0.0, ref.t_end + 1e-9, PLAN_SAMPLE_DT)
    xy = np.array([ref.state(s)[:2] for s in ts])
    np.savez(path, t=ts, xy=xy, yaw=np.array([ref.yaw(s) for s in ts]), knots_t=ref.t, knots_x=ref.x,
             tube_radius=plan.tube_radius, circle_radius=plan.circle_radius, heading_margin=cfg.heading_margin,
             r_extra=plan.info.get("r_extra", 0.0), min_clearance=plan.min_clearance)


def narrowest_opening(geometry):
    """(width, x) of the narrowest row of obstacles, by the widest free interval across each row (rows grouped by
    obstacle x, as planner_adapter.corridor_seed does)."""
    rows = {}
    for o in geometry.obstacles:
        rows.setdefault(round(float(o[:, 0].mean()), 2), []).append(o)
    y_lo, y_hi = geometry.bounds[2], geometry.bounds[3]
    best = (np.inf, None)
    for x, members in rows.items():
        edge, widest = y_lo, 0.0
        for a, b in sorted((o[:, 1].min(), o[:, 1].max()) for o in members):
            widest = max(widest, a - edge)
            edge = max(edge, b)
        widest = max(widest, y_hi - edge)
        best = min(best, (float(widest), x))
    return best


def footprint_check(course_file, cfg):
    """Reason the mid layer's footprint cannot pass the course, or None. Each footprint circle must clear both sides of
    an opening by radius + safety margin + tube + heading margin (tube 0 when cfg.use_tube is False), so an opening
    narrower than twice that has no plan.
    Checked before planning because the planner does not give up quickly there: A* fails, the corridor warm start
    takes over, and IPOPT can run for more than half an hour on a problem with no solution."""
    from trackA.mid_layer.planner_adapter import planning_tube_radius, load_course
    tube = planning_tube_radius(60.0, cfg)
    need = 2.0 * (cfg.robot_radius + tube + cfg.heading_margin)    # robot_radius includes the safety margin
    width, x = narrowest_opening(load_course(course_file))
    if width < need:
        return (f"opening at x = {x:.2f} m is {width:.3f} m wide; the footprint needs {need:.3f} m "
                f"(2 x (circle with margin {cfg.robot_radius:.3f} + tube {tube:.3f} + heading "
                f"{cfg.heading_margin:.3f})); not planned")
    return None


def midlayer_config(job: dict):
    """MidLayerConfig for a midlayer job: run_midlayer --controller tube, plus the job's tube switch, time weight,
    speed cap and footprint margin. Friction settings (mu_plan 0.5, mu_lo 0.3) stay the defaults for every controller,
    so the tube tracker and the disturbance check use robust's model in every run; the feet use the job's cone_mu.

    A speed cap c sets the planner's and the QP's limit on ramp and flat (v_ramp = v_max = c), raises the command
    limits so they stay above it (v_cmd_max_ramp >= c + 0.2, v_cmd_max >= c + 0.3), and sets the planner's initial
    duration guess from 0.6 c so the time optimization's bounds (0.65x to 1.25x of the guess) allow the cap."""
    from trackA.mid_layer.config import MidLayerConfig
    cfg = replace(MidLayerConfig(), use_qp=True, use_tube=job.get("use_tube", True),
                  time_weight=job.get("time_weight", 0.0))
    cap = job.get("v_cap")
    if cap is not None:
        cfg = replace(cfg, v_max=cap, v_ramp=cap, v_cmd_max=max(cfg.v_cmd_max, cap + 0.3),
                      v_cmd_max_ramp=max(cfg.v_cmd_max_ramp, cap + 0.2), plan_nominal_speed=0.6 * cap)
    if job.get("r_safety_three") is not None:
        cfg = replace(cfg, r_safety_three=float(job["r_safety_three"]))
    return cfg


def point_to_path(points, path):
    """Distance from each point to the polyline `path` (both (n, 2)) [m]."""
    a, b = path[:-1], path[1:]
    ab = b - a
    L2 = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
    best = np.full(len(points), np.inf)
    for i in range(0, len(points), 500):                 # chunks keep the (points x segments) arrays small
        p = points[i:i + 500, None, :]
        u = np.clip(np.einsum("pmj,mj->pm", p - a[None], ab) / L2, 0.0, 1.0)
        d = np.linalg.norm(p - (a[None] + u[..., None] * ab[None]), axis=2)
        best[i:i + 500] = d.min(axis=1)
    return best


def drift_metrics(log, plan_file, cfg, ref_tube: float) -> dict:
    """How far a mid-layer run strayed from its plan, split into the two parts that matter differently:
    cross-track drift (distance to the planned path, whatever the timing: this is what can reach an obstacle) and
    along-track lag (the rest of the distance to the reference point at the same time: falling behind the plan's
    schedule, which on its own costs time, not clearance). Also the share of feedback updates whose velocity command
    was clipped, achieved speed, and the plan's peak speed. ref_tube: the tube to compare drift with (robust's, for
    every controller); drift_over_margin compares it with the job's own footprint margin r_safety."""
    plan = np.load(plan_file)
    path = np.asarray(plan["xy"], dtype=float)
    pos = np.asarray(log["base_pos"], dtype=float)[::SAMPLE_EVERY, :2]
    cross = point_to_path(pos, path)
    ref = np.asarray(log["mid_ref_error"], dtype=float)[::SAMPLE_EVERY]
    lag = np.sqrt(np.maximum(ref ** 2 - cross ** 2, 0.0))
    v = np.linalg.norm(np.asarray(log["base_lin_vel"], dtype=float)[:, :2], axis=1)
    moving = v[v > MOVING_SPEED]
    sat = np.asarray(log["mid_cmd_saturated"], dtype=bool)
    knots_v = np.asarray(plan["knots_x"], dtype=float)[:, 2:4]
    return dict(plan_speed_max=float(np.linalg.norm(knots_v, axis=1).max()),
                achieved_speed_mean=float(moving.mean()) if len(moving) else 0.0,
                achieved_speed_p95=float(np.percentile(moving, 95)) if len(moving) else 0.0,
                cross_track_max=float(cross.max()), cross_track_p95=float(np.percentile(cross, 95)),
                lag_max=float(lag.max()), lag_p95=float(np.percentile(lag, 95)), ref_error_max=float(ref.max()),
                drift_over_tube=None if ref_tube <= 0 else float(cross.max() / ref_tube),
                drift_over_margin=float(cross.max() / cfg.r_safety),
                cmd_saturated_fraction=float(sat.mean()))


def disturbance_check(log, course_cfg, cfg) -> dict:
    """Austin's Task 2.5 analyzer (trackA.sim.analyze_task25) on the run, against robust's disturbance model, with a
    label: "inside" (no tube exceedance and at most DISTURBANCE_TOLERANCE of intervals over r_w), "outside" otherwise.
    Saturation is reported next to it, so occasional clipping inside the model can be told from running outside it."""
    from trackA.sim.analyze_task25 import analyze
    from trackC.course import Course
    try:
        s, _ = analyze(log, Course(course_cfg["course"]), cfg)
    except Exception as e:                       # a failed check is recorded, never fatal to the run's result
        return dict(model_label=None, analyzer_error=f"{type(e).__name__}: {str(e)[:300]}")
    frac = s["disturbance_exceedances"] / max(1, s["feedback_intervals"])
    inside = s["tube_exceedances"] == 0 and frac <= DISTURBANCE_TOLERANCE
    return dict(max_disturbance_pnorm=s["max_disturbance_pnorm"], r_w_pnorm=s["r_w_pnorm"],
                disturbance_exceedances=s["disturbance_exceedances"], disturbance_exceedance_fraction=frac,
                tube_exceedances=s["tube_exceedances"], max_error_over_tube=s["max_error_over_tube_before_reset"],
                saturated_intervals=s["saturated_intervals"], longest_saturated_s=s["longest_saturated_stretch_s"],
                model_label="inside" if inside else "outside", analyzer_error=None)


def simulate_midlayer(job: dict):
    from trackA.mid_layer.controller import TubeMidLayer
    from trackA.mid_layer.planner_adapter import NoFeasiblePlan, planning_tube_radius, plan_for_course
    from trackA.sim.run_waypoints import run

    cfg = midlayer_config(job)
    reason = footprint_check(job["course_file"], cfg)
    if reason:
        return None, dict(plan_failure=reason)
    store = {}

    def factory(spawn_xy, spawn_yaw):
        plan = plan_for_course(job["course_file"], spawn_xy, spawn_yaw, cfg)
        save_plan(plan, cfg, Path(job["plan_out"]))
        store["plan"] = plan
        return TubeMidLayer(plan, cfg)

    try:
        summary = run(job["course_file"], start_pose=start_pose(job), timeout=job["timeout"], render=False,
                      log_dir=job["log_dir"], plot=False, mpc_kind="perfoot", mu_feet=[job["cone_mu"]] * 4, tag=job["id"],
                      follower_factory=factory)
    except NoFeasiblePlan as err:
        return None, dict(plan_failure=str(err))
    plan = store["plan"]
    # The tube the tube metrics compare against: the plan's own, or for nominal_mpc the one robust would have used
    metrics_tube = plan.tube_radius if cfg.use_tube else planning_tube_radius(plan.T, replace(cfg, use_tube=True))
    extra = dict(tube_margin=plan.tube_radius + cfg.heading_margin, plan_tube=plan.tube_radius,
                 metrics_tube=metrics_tube, use_tube=cfg.use_tube, plan_file=job["plan_out"], plan_T=plan.T,
                 plan_attempts=plan.attempts, plan_clearance=plan.min_clearance,
                 plan_seed=plan.info.get("seed"), plan_friction_mu=plan.info.get("friction_mu"),
                 v_max=cfg.v_max, v_ramp=cfg.v_ramp, v_cmd_max=cfg.v_cmd_max, v_cmd_max_ramp=cfg.v_cmd_max_ramp,
                 r_safety=cfg.r_safety, mu_feet=job["cone_mu"])
    for key in ("initial_T", "optimized_T", "duration_objective", "provisional_objective",
                "duration_attempts", "duration_failures", "duration_fallback",
                "final_objective", "peak_reference_speed_mps", "peak_reference_accel_mps2"):
        if key in plan.info:
            extra[key] = plan.info[key]
    return summary, extra


def main(job_path: str):
    job = json.loads(Path(job_path).read_text())
    out = Path(job["result_file"])
    result = {}
    try:
        simulate = simulate_midlayer if job.get("follower") == "midlayer" else simulate_path
        summary, extra = simulate(job)
        if summary is None:                       # the mid layer's planner found no route
            result = dict(no_plan_metrics(extra["plan_failure"]))
        else:
            with open(job["course_file"]) as f:
                cfg = yaml.safe_load(f)
            log = np.load(summary["log"], allow_pickle=True)
            job = dict(job, **{k: v for k, v in extra.items() if k == "tube_margin"})
            result = run_metrics(log, cfg, job)
            if job.get("follower") == "midlayer":
                result.update(tube_metrics(log, extra["metrics_tube"]))
                mid_cfg = midlayer_config(job)
                try:
                    result.update(drift_metrics(log, extra["plan_file"], mid_cfg, extra["metrics_tube"]))
                except Exception as e:
                    result["drift_error"] = f"{type(e).__name__}: {str(e)[:300]}"
                result.update(disturbance_check(log, cfg, mid_cfg))
            result.update(extra)
            result["log"] = summary["log"]
    except Exception as e:                        # a crash is a result too: record it and move on
        result = dict(outcome="crashed", reached_goal=False, error=f"{type(e).__name__}: {e}",
                      traceback=traceback.format_exc(limit=5))
    result.update({k: job.get(k) for k in JOB_KEYS if k not in result})
    result["start_pose"] = job["start_pose"]
    out.write_text(json.dumps(result, indent=1, default=str))


if __name__ == "__main__":
    main(sys.argv[1])
