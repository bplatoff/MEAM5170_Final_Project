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

JOB_KEYS = ("id", "controller", "variant", "gap", "seed", "cone_mu", "tube_margin", "time_weight", "use_tube")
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


def simulate_midlayer(job: dict):
    from trackA.mid_layer.config import MidLayerConfig
    from trackA.mid_layer.controller import TubeMidLayer
    from trackA.mid_layer.planner_adapter import NoFeasiblePlan, planning_tube_radius, plan_for_course
    from trackA.sim.run_waypoints import run

    # run_midlayer --controller tube, everything else default; nominal_mpc turns the tube off
    cfg = replace(MidLayerConfig(), use_qp=True, use_tube=job.get("use_tube", True),
                  time_weight=job.get("time_weight", 0.0))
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
                      log_dir=job["log_dir"], plot=False, mpc_kind="perfoot", mu_feet=[cfg.mu_lo] * 4, tag=job["id"],
                      follower_factory=factory)
    except NoFeasiblePlan as err:
        return None, dict(plan_failure=str(err))
    plan = store["plan"]
    # The tube the tube metrics compare against: the plan's own, or for nominal_mpc the one robust would have used
    metrics_tube = plan.tube_radius if cfg.use_tube else planning_tube_radius(plan.T, replace(cfg, use_tube=True))
    extra = dict(tube_margin=plan.tube_radius + cfg.heading_margin, plan_tube=plan.tube_radius,
                 metrics_tube=metrics_tube, use_tube=cfg.use_tube, plan_file=job["plan_out"], plan_T=plan.T,
                 plan_attempts=plan.attempts, plan_clearance=plan.min_clearance,
                 plan_seed=plan.info.get("seed"), plan_friction_mu=plan.info.get("friction_mu"))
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
