"""Batch runner (task 2.3g, decision C2): seeded trials over courses, gap widths, variants and controllers.

    python -m trackC.batch --course trackC/courses/mixed_v1.yaml --gaps 0.6:1.1:0.1 --variants low high \\
        --seeds 20 --controllers nominal_mpc robust --workers 3
    python -m trackC.batch --resume data/batch/<timestamp>          # run only the jobs without a result
    python -m trackC.batch --summarize data/batch/<timestamp> --publish results/batch/<name>

One job = one controller on one course variant (gap, patch class) with one seed. Seed i draws both the friction
values and the start pose, from separate generators (A1.1); every controller gets the same seeds, so they face
identical terrain and starts. Steps:

  1. scenes   build each (gap, variant, seed) scene once, in this process, and install it only if it changed
  2. plans    path controllers (robust_follower, and the retired nominal): plan each (planning profile, gap, seed) once, in
              parallel: footprint and start yaw per A2.3 and Austin's config_for_initial_yaw, inflated by the
              controller's tube. No route -> "no feasible plan". The mid-layer controllers (robust, and
              nominal_mpc, the same with no tube) plan inside their own job with Jacob's planner_adapter, as his
              stage 2 runs do.
  3. runs     one process per job (trackC.batch_sim), a few at a time; each writes results/<job>.json. A progress
              bar at the bottom of the terminal shows jobs done, outcome counts and time left.
  4. summary  runs.csv, summary.csv / summary.md by controller x variant x gap, two plots (A3.5) and the poster
              outcome figure (poster_outcomes.png)

Run folders hold logs and are ignored by git (data/). Small summaries can be copied into the repo with --publish (C4).
"""
import argparse
import csv
import hashlib
import json
import subprocess
import sys
import time
from contextlib import contextmanager
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, as_completed
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

from trackC.course_spec import MU_NOMINAL, load_course_cfg
from trackC.friction_map import PriorFrictionMap
from trackC.metrics import no_plan_metrics
from trackC.start_pose import (HEADING_ALLOWANCE, PLAN_SAFETY_MARGIN, ROBOT_LENGTH, ROBOT_WIDTH, ROBUST_TUBE_RADIUS,
                               sample_start)

REPO = Path(__file__).resolve().parents[1]

# Controllers. `available: False` ones are listed so the matrix and summaries already know them; they raise a clear
# error until their pieces land. cone_mu is the friction every foot's MPC cone uses; tube_margin inflates the plan.
# follower "path": PathFollower on a path planned in step 2. "midlayer": the tube mid layer, planned in its job.
# `retired` ones keep their settings, so old runs still resume and summarize, but new sweeps refuse them; delete the
# key to run one again.
CONTROLLERS = {
    "nominal_follower": dict(
        available=True, follower="path", cone_mu=MU_NOMINAL, tube_margin=0.0, v_ref=0.4,
        retired="replaced by nominal_mpc and the mid-layer nominal (Dec 9, 2026); was 'nominal' in the R1 runs",
        note="stage 1: per-foot MPC with cones at 0.5, path follower on a plan with no tube"),
    "nominal": dict(
        available=True, follower="midlayer", cone_mu=MU_NOMINAL, tube_margin=None, v_ref=None, use_tube=False,
        note="nominal MPC: the robust mid layer (QP + LQR) with no tube and cones at the planner's 0.5, so plan and "
             "feet agree and nothing is held back for low friction. Footprint + 0.05 m + heading allowance only"),
    "robust_follower": dict(
        available=True, follower="path", cone_mu=PriorFrictionMap().mu_lo,
        tube_margin=ROBUST_TUBE_RADIUS + HEADING_ALLOWANCE, v_ref=0.2,
        note="interim robust: plan inflated by the full tube, cones at mu_lo = 0.3, path follower. Stands in for "
             "'robust' until the mid layer is merged; it has no tube feedback"),
    "robust": dict(
        available=True, follower="midlayer", cone_mu=PriorFrictionMap().mu_lo, tube_margin=None, v_ref=None,
        use_tube=True,
        note="mid-layer tube MPC (QP + LQR) with cones at mu_lo = 0.3, on a plan from Jacob's planner_adapter "
             "inflated by its own tube; settings as trackA.sim.run_midlayer --controller tube"),
    "nominal_mpc": dict(
        available=True, follower="midlayer", cone_mu=PriorFrictionMap().mu_lo, tube_margin=None, v_ref=None,
        use_tube=False,
        note="'robust' with the tube removed: same QP, LQR, cones at mu_lo = 0.3 and margins, but no QP tightening "
             "and a plan inflated by footprint + 0.05 m + heading allowance only. Isolates what the tube buys"),
    "margin10": dict(
        available=True, follower="midlayer", cone_mu=PriorFrictionMap().mu_lo, tube_margin=None, v_ref=None,
        use_tube=False, r_safety_three=0.10,
        note="fixed-margin baseline: nominal_mpc (cones 0.3, no tube) with a 10 cm safety margin per footprint circle "
             "instead of 5 cm, in both the plan and the QP"),
    "margin20": dict(
        available=True, follower="midlayer", cone_mu=PriorFrictionMap().mu_lo, tube_margin=None, v_ref=None,
        use_tube=False, r_safety_three=0.20,
        note="fixed-margin baseline: as margin10 with a 20 cm margin"),
    "learned": dict(available=False, needs="the certificate layer's friction map (task 3.3)"),
    "oracle": dict(available=False, needs="per-foot true friction in run() (Jacob's run() interface)"),
}

PLANNER_BASE = dict(
    N=75, horizon_mode="astar_length", cruise_speed_mps=0.3, time_buffer_s=2.0, max_speed=0.5,
    friction_mu=MU_NOMINAL,                       # A5: the robust baseline's acceleration limit
    smoothness_weight=1.0, robot_length=ROBOT_LENGTH, robot_width=ROBOT_WIDTH, r_safety=PLAN_SAFETY_MARGIN,
    astar_resolution=0.05, astar_clearance=0.01, footprint_model="three_circle", footprint_yaw_mode="path_tangent")


# ---------------------------------------------------------------- job matrix
def parse_gaps(text):
    """'0.6:1.1:0.1' -> [0.6, 0.7, ..., 1.1]; '0.8,1.0' -> [0.8, 1.0]; None -> [None] (course without a gap)."""
    if text is None:
        return [None]
    if ":" in text:
        a, b, s = (float(v) for v in text.split(":"))
        return [round(float(g), 3) for g in np.arange(a, b + s / 2, s)]
    return [round(float(g), 3) for g in text.split(",")]


def parse_v_caps(text):
    """'0.18,0.22' -> [0.18, 0.22]; '0.2:0.4:0.1' -> [0.2, 0.3, 0.4]; None -> [None] (MidLayerConfig's own limits)."""
    caps = parse_gaps(text)
    if any(c is not None and not 0.0 < c <= 2.0 for c in caps):
        raise ValueError("speed caps must be in (0, 2] m/s")
    return caps


def build_jobs(controllers, variants, gaps, seeds, time_weight=0.0, v_caps=(None,)) -> list:
    """Every combination, seed-major: all of seed 0 (every cap, controller, variant and gap), then all of seed 1, ...
    so a sweep stopped early still holds complete replicates. Job ids are readable and unique.
    v_caps: the mid layer's speed cap per job [m/s] (planner max speed and the QP's v_max, on ramp and flat);
    None keeps MidLayerConfig's limits. A cap is only for midlayer controllers."""
    if not np.isfinite(time_weight) or time_weight < 0.0:
        raise ValueError("time_weight must be finite and nonnegative")
    for ctrl in controllers:
        spec = CONTROLLERS[ctrl]
        if spec.get("retired"):
            raise SystemExit(f"controller '{ctrl}' is retired: {spec['retired']}")
        if not spec["available"]:
            raise SystemExit(f"controller '{ctrl}' is not available yet: needs {spec['needs']}")
        if time_weight > 0.0 and spec["follower"] != "midlayer":
            raise ValueError("positive time_weight requires a midlayer controller")
        if any(c is not None for c in v_caps) and spec["follower"] != "midlayer":
            raise ValueError("a speed cap requires a midlayer controller")
    jobs = []
    for seed in seeds:
        for cap in v_caps:
            for ctrl in controllers:
                spec = CONTROLLERS[ctrl]
                for variant in variants:
                    for gap in gaps:
                        gid = "nogap" if gap is None else f"g{gap:.2f}"
                        vid = variant or "file"
                        cid = "" if cap is None else f"_v{cap:.2f}"
                        jobs.append(dict(id=f"{ctrl}{cid}_{vid}_{gid}_s{seed:03d}", controller=ctrl, variant=variant,
                                         gap=gap, seed=seed, follower=spec["follower"], cone_mu=spec["cone_mu"],
                                         tube_margin=spec["tube_margin"], v_ref=spec["v_ref"],
                                         use_tube=spec.get("use_tube", True), time_weight=float(time_weight),
                                         v_cap=cap, r_safety_three=spec.get("r_safety_three")))
    return jobs


# ---------------------------------------------------------------- scenes and plans
def ensure_scene(course_path, variant, gap, seed) -> dict:
    """Build one scene and install it only if it is missing or changed. Returns terrain_gen's info (with the
    expanded course dict under 'cfg' and the scene name under 'name')."""
    import gym_quadruped
    from trackC.terrain_gen import build, install
    xml, info = build(course_path, seed, gap=gap, variant=variant)
    target = Path(gym_quadruped.__file__).parent / "robot_model" / f"scene_{info['name']}.xml"
    if not target.exists() or target.read_text() != xml:
        install(info["name"], xml)
    return info


@contextmanager
def output_to(path):
    """Send this process's stdout and stderr (including IPOPT's, which prints from C) to a file."""
    import os
    sys.stdout.flush()
    sys.stderr.flush()
    saved = os.dup(1), os.dup(2)
    with open(path, "w") as f:
        os.dup2(f.fileno(), 1)
        os.dup2(f.fileno(), 2)
        try:
            yield
        finally:
            sys.stdout.flush()
            sys.stderr.flush()
            os.dup2(saved[0], 1)
            os.dup2(saved[1], 2)
            os.close(saved[0])
            os.close(saved[1])


def plan_job(args):
    """Plan one (profile, gap, seed) in a pool worker; the solver's output goes to <plan file>.log."""
    with output_to(Path(args[-1]).with_suffix(".log")):
        return _plan_job(args)


def _plan_job(args):
    """Returns (key, path xy or None, info)."""
    key, course_path, variant, gap, seed, tube_margin, plan_file = args
    from planning.direct_collocation import plan_trajectory
    from planning.start_yaw_config import config_for_initial_yaw
    from trackC.planner_env import planner_problem
    cfg = load_course_cfg(course_path, gap=gap, variant=variant)
    pose = sample_start(cfg, seed)
    problem = planner_problem(cfg, start=(pose.x, pose.y))
    config = dict(PLANNER_BASE)
    if tube_margin > 0:
        config["tube_position_margin_m"] = tube_margin
    config = config_for_initial_yaw(config, initial_yaw_rad=pose.yaw)
    t0 = time.time()
    try:
        result = plan_trajectory(problem.start_state, problem.goal_state, problem.environment, config)
        if not result["success"]:
            return key, None, dict(reason=f"NLP did not converge: {result.get('return_status')}",
                                   seconds=time.time() - t0)
    except Exception as e:                                   # A* found no route, or the NLP failed to build
        return key, None, dict(reason=f"{type(e).__name__}: {str(e)[:300]}", seconds=time.time() - t0)
    xy = np.asarray(result["x"])[:, :2]
    np.savez(plan_file, xy=xy, t=np.asarray(result["t"]))
    return key, plan_file, dict(seconds=time.time() - t0, T=float(result["t"][-1]))


# ---------------------------------------------------------------- run folder
def git_state():
    rev = subprocess.run(["git", "-C", str(REPO), "rev-parse", "--short", "HEAD"], capture_output=True, text=True)
    dirty = subprocess.run(["git", "-C", str(REPO), "status", "--porcelain"], capture_output=True, text=True)
    return dict(commit=rev.stdout.strip(), dirty=bool(dirty.stdout.strip()))


def prepare(run_dir: Path, a) -> list:
    """Write the manifest, build scenes, plan, and write one job file per job. Returns the jobs."""
    for sub in ("jobs", "courses", "plans", "results", "logs", "stdout"):
        (run_dir / sub).mkdir(parents=True, exist_ok=True)
    course_path = str(Path(a.course))
    seeds = list(range(a.seeds)) if a.seed_list is None else a.seed_list
    gaps = parse_gaps(a.gaps)
    variants = a.variants or [None]
    v_caps = parse_v_caps(a.v_caps)
    jobs = build_jobs(a.controllers, variants, gaps, seeds, time_weight=a.time_weight, v_caps=v_caps)
    manifest = dict(created=datetime.now().isoformat(timespec="seconds"), course=course_path,
                    course_sha256=hashlib.sha256(Path(course_path).read_bytes()).hexdigest(), gaps=gaps,
                    variants=variants, seeds=seeds, v_caps=v_caps, controllers={c: CONTROLLERS[c] for c in a.controllers},
                    timeout=a.timeout, time_weight=a.time_weight, planner=PLANNER_BASE, git=git_state(), jobs=len(jobs))
    (run_dir / "manifest.json").write_text(json.dumps(manifest, indent=1, default=str))

    print(f"{len(jobs)} jobs; at about {MINUTES_PER_JOB:.0f} min per job per worker, roughly "
          f"{len(jobs) * MINUTES_PER_JOB / max(1, a.workers) / 60:.1f} h with {a.workers} worker(s); building scenes")
    scenes = {}
    for v in variants:
        for g in gaps:
            for s in seeds:
                info = ensure_scene(course_path, v, g, s)
                cfg = info["cfg"]
                cfg["name"] = info["name"]                         # run_waypoints loads the scene by this name
                scenes[(v, g, s)] = cfg

    plans, tasks = {}, {}
    for j in jobs:
        if j["follower"] != "path":
            continue
        key = (j["tube_margin"], j["gap"], j["seed"])              # the friction variant does not change the plan
        if key not in tasks:
            gid = "nogap" if j["gap"] is None else f"g{j['gap']:.2f}"
            plan_file = run_dir / "plans" / f"tube{j['tube_margin']:.3f}_{gid}_s{j['seed']:03d}.npz"
            tasks[key] = (key, course_path, j["variant"], j["gap"], j["seed"], j["tube_margin"], str(plan_file))
    if tasks:
        print(f"planning {len(tasks)} path(s)")
        with ProcessPoolExecutor(max_workers=a.workers) as pool, progress(len(tasks), "plans") as bar:
            for fut in as_completed([pool.submit(plan_job, t) for t in tasks.values()]):
                key, plan_file, info = fut.result()
                plans[key] = (plan_file, info)
                bar.write(f"  plan tube {key[0]:.3f} gap {key[1]} seed {key[2]}: "
                          f"{'ok' if plan_file else 'no route'} ({info['seconds']:.0f} s)")
                bar.update(1)

    for j in jobs:
        cfg = scenes[(j["variant"], j["gap"], j["seed"])]
        pose = sample_start(cfg, j["seed"])
        if j["follower"] == "path":
            plan_file, plan_info = plans[(j["tube_margin"], j["gap"], j["seed"])]
        else:                                                      # planned inside the job (batch_sim)
            plan_file, plan_info = None, dict(planner="trackA.mid_layer.planner_adapter, in the job")
            j["plan_out"] = str(run_dir / "plans" / f"{j['id']}.npz")
        course_cfg = dict(cfg)
        course_cfg["course"] = dict(cfg["course"], start=[pose.x, pose.y])
        course_file = run_dir / "courses" / f"{j['id']}.yaml"
        course_file.write_text(yaml.safe_dump(course_cfg, sort_keys=False))
        j.update(start_pose=dict(x=pose.x, y=pose.y, yaw=pose.yaw), course_file=str(course_file),
                 plan_file=plan_file, plan_info=plan_info, timeout=a.timeout, log_dir=str(run_dir / "logs"),
                 result_file=str(run_dir / "results" / f"{j['id']}.json"))
        (run_dir / "jobs" / f"{j['id']}.json").write_text(json.dumps(j, indent=1, default=str))
    return jobs


MINUTES_PER_JOB = 10.0      # wall time of one mid-layer run on the i7-6700K with 4 parallel jobs (R1); for the estimate only

INTERRUPTED = (-2, 130, -15, 143)          # return codes of a job stopped by Ctrl-C (SIGINT) or SIGTERM


def interrupted_by_hand(result_file: Path) -> bool:
    """A 'crashed' result that an older version wrote for a job stopped with Ctrl-C (its log ends in KeyboardInterrupt)."""
    try:
        r = json.loads(result_file.read_text())
    except (OSError, ValueError):
        return False
    if r.get("outcome") != "crashed" or not str(r.get("error", "")).startswith("no result written"):
        return False
    out = result_file.parent.parent / "stdout" / f"{result_file.stem}.txt"
    return out.exists() and "KeyboardInterrupt" in out.read_text(errors="replace")[-4000:]


def run_one(job: dict, run_dir: Path, wall_timeout: float) -> str:
    result_file = Path(job["result_file"])
    if job.get("follower", "path") == "path" and job["plan_file"] is None:   # no route: nothing to simulate
        r = no_plan_metrics(job["plan_info"]["reason"])
        r.update({k: job.get(k) for k in ("id", "controller", "variant", "gap", "seed", "cone_mu", "tube_margin",
                                          "v_cap", "use_tube", "r_safety_three", "time_weight")})
        r["start_pose"] = job["start_pose"]
        result_file.write_text(json.dumps(r, indent=1, default=str))
        return r["outcome"]
    with open(run_dir / "stdout" / f"{job['id']}.txt", "w") as out:
        try:
            proc = subprocess.run([sys.executable, "-m", "trackC.batch_sim",
                                   str(run_dir / "jobs" / f"{job['id']}.json")],
                                  cwd=REPO, stdout=out, stderr=subprocess.STDOUT, timeout=wall_timeout)
            if proc.returncode in INTERRUPTED and not result_file.exists():
                return "interrupted"                               # Ctrl-C: no result, so --resume runs it again
        except subprocess.TimeoutExpired:
            pass
    if not result_file.exists():
        r = dict(outcome="crashed", reached_goal=False, error="no result written (wall-clock timeout or hard crash)")
        r.update({k: job.get(k) for k in ("id", "controller", "variant", "gap", "seed", "cone_mu", "tube_margin",
                                          "v_cap", "use_tube", "r_safety_three", "time_weight")})
        result_file.write_text(json.dumps(r, indent=1, default=str))
    return json.loads(result_file.read_text())["outcome"]


def progress(total: int, desc: str):
    """A progress bar that stays on the bottom line of the terminal; bar.write() prints above it."""
    from tqdm import tqdm
    return tqdm(total=total, desc=desc, unit="job", dynamic_ncols=True, smoothing=0.1,
                bar_format="{desc}: {n_fmt}/{total_fmt} |{bar}| {elapsed} elapsed, ~{remaining} left {postfix}")


def run_all(jobs, run_dir: Path, workers: int, wall_timeout: float):
    for j in jobs:                                             # results of runs stopped by hand are not results
        if Path(j["result_file"]).exists() and interrupted_by_hand(Path(j["result_file"])):
            Path(j["result_file"]).unlink()
    todo = [j for j in jobs if not Path(j["result_file"]).exists()]
    print(f"running {len(todo)} of {len(jobs)} jobs with {workers} worker(s); "
          f"each job's output goes to {run_dir / 'stdout'}")
    counts = {}
    with ThreadPoolExecutor(max_workers=workers) as pool, progress(len(todo), "runs") as bar:
        futs = {pool.submit(run_one, j, run_dir, wall_timeout): j for j in todo}
        for fut in as_completed(futs):
            outcome = fut.result()
            if outcome == "interrupted":
                continue
            counts[outcome] = counts.get(outcome, 0) + 1
            bar.write(f"  {futs[fut]['id']}: {outcome}")
            bar.set_postfix_str(" ".join(f"{k} {v}" for k, v in sorted(counts.items())), refresh=False)
            bar.update(1)


# ---------------------------------------------------------------- summary
ROW_KEYS = ("id", "controller", "v_cap", "variant", "gap", "seed", "cone_mu", "r_safety_three", "time_weight", "use_tube", "plan_T", "duration_attempts", "duration_fallback", "metrics_tube", "outcome", "reached_goal", "time_to_goal", "ramp_time",
            "collision_steps", "body_clearance", "circle_slack", "tube_used", "slips", "slip_ratio_median",
            "limit_fraction", "sim_time", "plan_failure", "error", "plan_tube", "ref_tube_used_median",
            "ref_tube_used_max", "time_outside_tube", "pos_over_radius_max", "tube_violations",
            # speed sweep (Dec 9): drift from the plan, lag behind it, clipping, and Austin's disturbance check
            "plan_speed_max", "achieved_speed_mean", "achieved_speed_p95", "cross_track_max", "cross_track_p95",
            "lag_max", "lag_p95", "ref_error_max", "drift_over_tube", "drift_over_margin", "cmd_saturated_fraction",
            "longest_saturated_s", "max_disturbance_pnorm", "r_w_pnorm", "disturbance_exceedance_fraction",
            "tube_exceedances", "model_label", "analyzer_error")
PASS_RATE_TARGET = 0.8


def _mean(vals):
    vals = [v for v in vals if v is not None and v == v]
    return float(np.mean(vals)) if vals else None


def _median(vals):
    vals = [v for v in vals if v is not None and v == v]
    return float(np.median(vals)) if vals else None


def summarize(run_dir: Path, publish: Path | None = None):
    rows = [json.loads(p.read_text()) for p in sorted((run_dir / "results").glob("*.json"))]
    if not rows:
        raise SystemExit(f"no results in {run_dir / 'results'}")
    with open(run_dir / "runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=ROW_KEYS, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)

    groups = {}
    for r in rows:
        groups.setdefault((r["controller"], r.get("v_cap"), r["variant"] or "-", r["gap"]), []).append(r)
    summary = []
    for (ctrl, cap, variant, gap), rs in sorted(groups.items(),
                                                key=lambda kv: (kv[0][0], kv[0][1] or 0, kv[0][2], kv[0][3] or 0)):
        ok = [r for r in rs if r["outcome"] == "success"]
        counts = {o: sum(r["outcome"] == o for r in rs) for o in
                  ("success", "collision", "fall", "timeout", "no_feasible_plan", "crashed")}
        summary.append(dict(
            controller=ctrl, v_cap=cap, variant=variant, gap=gap, runs=len(rs), pass_rate=len(ok) / len(rs), **counts,
            time_to_goal_mean=_mean([r.get("time_to_goal") for r in ok]),
            time_to_goal_median=float(np.median([r["time_to_goal"] for r in ok])) if ok else None,
            ramp_time_mean=_mean([r.get("ramp_time") for r in ok]),
            body_clearance_min=min((r["body_clearance"] for r in rs if r.get("body_clearance") is not None),
                                   default=None),
            tube_used_max=max((r["tube_used"] for r in rs if r.get("tube_used") is not None), default=None),
            ref_tube_used_median=_median([r.get("ref_tube_used_median") for r in rs]),
            ref_tube_used_max=max((r["ref_tube_used_max"] for r in rs if r.get("ref_tube_used_max") is not None),
                                  default=None),
            slips_mean=_mean([r.get("slips") for r in rs]),
            limit_fraction_mean=_mean([r.get("limit_fraction") for r in rs]),
            achieved_speed_mean=_mean([r.get("achieved_speed_mean") for r in rs]),
            cross_track_max=max((r["cross_track_max"] for r in rs if r.get("cross_track_max") is not None),
                                default=None),
            cross_track_p95_mean=_mean([r.get("cross_track_p95") for r in rs]),
            lag_max=max((r["lag_max"] for r in rs if r.get("lag_max") is not None), default=None),
            cmd_saturated_fraction_mean=_mean([r.get("cmd_saturated_fraction") for r in rs]),
            outside_model=sum(r.get("model_label") == "outside" for r in rs)))
    with open(run_dir / "summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        w.writerows(summary)

    smallest = {}
    for s in summary:
        if s["gap"] is not None and s["pass_rate"] >= PASS_RATE_TARGET:
            k = (s["controller"], s["variant"])
            smallest[k] = min(smallest.get(k, 9.9), s["gap"])
    manifest = json.loads((run_dir / "manifest.json").read_text())
    fmt = lambda v, d=2: "n/a" if v is None else (f"{v:.{d}f}" if isinstance(v, float) else str(v))  # noqa: E731
    lines = [f"# Batch summary: {run_dir.name}", "",
             f"Course `{manifest['course']}`, commit {manifest['git']['commit']}"
             f"{' (uncommitted changes)' if manifest['git']['dirty'] else ''}, timeout {manifest['timeout']} s.", ""]
    for c, spec in manifest["controllers"].items():
        lines.append(f"- **{c}**: {spec.get('note', '')}")
    lines += ["", "| controller | cap [m/s] | variant | gap [m] | runs | pass | success / collision / fall / timeout / no plan / "
              "crashed | time to goal [s] | ramp [s] | min body clearance [m] | max tube used | "
              "path error / tube, median (worst) | slips / run | time at limit | speed [m/s] | cross-track max / p95 [m] | "
              "lag max [m] | clipped | outside model |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for s in summary:
        lines.append(
            f"| {s['controller']} | {fmt(s['v_cap'])} | {s['variant']} | {fmt(s['gap'])} | {s['runs']} | {s['pass_rate']:.0%} | "
            f"{s['success']} / {s['collision']} / {s['fall']} / {s['timeout']} / {s['no_feasible_plan']} / "
            f"{s['crashed']} | {fmt(s['time_to_goal_mean'], 1)} | {fmt(s['ramp_time_mean'], 1)} | "
            f"{fmt(s['body_clearance_min'], 3)} | {fmt(s['tube_used_max'])} | "
            f"{fmt(s['ref_tube_used_median'])} ({fmt(s['ref_tube_used_max'])}) | {fmt(s['slips_mean'], 1)} | "
            f"{fmt(s['limit_fraction_mean'])} | {fmt(s['achieved_speed_mean'])} | {fmt(s['cross_track_max'], 3)} / "
            f"{fmt(s['cross_track_p95_mean'], 3)} | {fmt(s['lag_max'], 3)} | {fmt(s['cmd_saturated_fraction_mean'])} | "
            f"{s['outside_model']} |")
    if smallest:
        lines += ["", f"Smallest gap cleared in at least {PASS_RATE_TARGET:.0%} of runs (A3.5):", ""]
        lines += [f"- {c}, {v} patch: {g:.2f} m" for (c, v), g in sorted(smallest.items())]
    (run_dir / "summary.md").write_text("\n".join(lines) + "\n")
    plot_summary(summary, run_dir)
    plot_poster(summary, run_dir)
    if publish:
        publish.mkdir(parents=True, exist_ok=True)
        for name in ("summary.md", "summary.csv", "runs.csv", "manifest.json", "pass_rate.png", "time_to_goal.png",
                     "poster_outcomes.png"):
            if (run_dir / name).exists():
                (publish / name).write_bytes((run_dir / name).read_bytes())
    print((run_dir / "summary.md").read_text())


def plot_summary(summary, run_dir: Path):
    if len({s.get("v_cap") for s in summary}) > 1:          # a speed sweep: trackC.sweep_report draws those
        return
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    series = {}
    for s in summary:
        if s["gap"] is not None:
            series.setdefault((s["controller"], s["variant"]), []).append(s)
    if not series:
        return
    for key, ylabel, fname in (("pass_rate", "pass rate", "pass_rate.png"),
                               ("time_to_goal_mean", "mean time to goal [s]", "time_to_goal.png")):
        fig, ax = plt.subplots(figsize=(6.5, 4))
        for (ctrl, variant), ss in sorted(series.items()):
            ss = sorted(ss, key=lambda s: s["gap"])
            xs = [s["gap"] for s in ss if s[key] is not None]
            ys = [s[key] for s in ss if s[key] is not None]
            ax.plot(xs, ys, "o-", label=f"{ctrl}, {variant} patch")
        if key == "pass_rate":
            ax.axhline(PASS_RATE_TARGET, color="0.6", ls="--", lw=1)
            ax.set_ylim(-0.05, 1.05)
        ax.set_xlabel("mid-ramp gap [m]")
        ax.set_ylabel(ylabel)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(run_dir / fname, dpi=150)
        plt.close(fig)


# Poster figure P3: sized to its box on the 40 x 30 in poster, so font sizes are printed sizes (24 pt and up).
POSTER_SIZE_IN = (11.4, 5.45)
POSTER_FONT_PT = 24
CONTROLLER_COLORS = {"nominal": "#95001A", "nominal_mpc": "#D1495B", "margin10": "#E9A23B", "margin20": "#7A9E3B",
                     "robust": "#0B1F5C", "robust_follower": "#4A6FA5", "nominal_follower": "#95001A"}
FAILURES = (("collision", "collided", "#4B5563", None), ("fall", "fell", "#9CA3AF", "//"),
            ("no_feasible_plan", "no plan", "#D1D5DB", None), ("other", "timeout / crash", "#FFFFFF", ".."))
VARIANT_TITLES = {"matched": "matched ground (\u03bc 0.5)", "low": "low-friction patch (\u03bc 0.3)", "high": "high-friction patch (\u03bc 0.7\u20130.8)",
                  "-": "course friction"}


def plot_poster(summary, run_dir: Path, out_name: str = "poster_outcomes.png"):
    """Stacked outcome counts per gap: one bar per controller, one panel per patch variant. The completed part of each
    bar and the bar's outline have the controller's color; failures are the same greys for every controller."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import matplotlib.ticker
    from matplotlib.patches import Patch
    rows = [s for s in summary if s["gap"] is not None]
    if not rows or len({s.get("v_cap") for s in summary}) > 1:   # a speed sweep: see trackC.sweep_report
        return None
    variants = [v for v in ("low", "high", "matched", "-") if any(s["variant"] == v for s in rows)]
    ctrls = [c for c in ("nominal", "nominal_mpc", "margin10", "margin20", "robust_follower", "robust")
             if any(s["controller"] == c for s in rows)]
    gaps = sorted({s["gap"] for s in rows}, reverse=True)                 # widest gap first: harder to the right
    plt.rcParams.update({"font.size": POSTER_FONT_PT, "hatch.linewidth": 1.5})
    fig, axes = plt.subplots(1, len(variants), figsize=POSTER_SIZE_IN, sharey=True, squeeze=False)
    width = 0.8 / len(ctrls)
    for ax, variant in zip(axes[0], variants):
        for ci, ctrl in enumerate(ctrls):
            for gi, gap in enumerate(gaps):
                s = next((r for r in rows if (r["controller"], r["variant"], r["gap"]) == (ctrl, variant, gap)), None)
                if s is None:
                    continue
                x = gi + (ci - (len(ctrls) - 1) / 2) * width
                parts = [(s["success"], CONTROLLER_COLORS.get(ctrl, "#6B7280"), None)]
                parts += [(s["timeout"] + s["crashed"] if key == "other" else s[key], color, hatch)
                          for key, _, color, hatch in FAILURES]
                bottom = 0
                for n, color, hatch in parts:
                    if n:
                        ax.bar(x, n, width * 0.92, bottom=bottom, color=color, hatch=hatch, edgecolor="#111111",
                               linewidth=1.0)
                        bottom += n
                edge = CONTROLLER_COLORS.get(ctrl, "#6B7280")       # outline: whose bar it is, even with 0 completed
                ax.bar(x, bottom, width * 0.92, fill=False, edgecolor=edge, linewidth=4)
        ax.set_xticks(range(len(gaps)), [f"{g:.2f}" for g in gaps])
        ax.set_xlabel("mid-ramp gap [m]")
        ax.set_title(VARIANT_TITLES.get(variant, variant), fontsize=POSTER_FONT_PT)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(width=2, length=8)
        ax.yaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))
    axes[0][0].set_ylabel("runs")
    handles = [Patch(facecolor=CONTROLLER_COLORS.get(c, "#6B7280"), edgecolor=CONTROLLER_COLORS.get(c, "#6B7280"),
                     linewidth=4, label=f"{c} completed") for c in ctrls]
    handles += [Patch(facecolor=color, hatch=hatch, edgecolor="#111111", label=label)
                for _, label, color, hatch in FAILURES]
    fig.legend(handles=handles, loc="upper center", ncol=3, frameon=False, fontsize=POSTER_FONT_PT,
               handlelength=1.2, columnspacing=1.0, borderaxespad=0.1)
    fig.tight_layout(rect=(0, 0, 1, 1 - 0.095 * ((len(handles) + 2) // 3)))
    fig.savefig(run_dir / out_name, dpi=300)
    plt.close(fig)
    plt.rcParams.update(plt.rcParamsDefault)
    return run_dir / out_name


# ---------------------------------------------------------------- CLI
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--course", default="trackC/courses/mixed_v1.yaml")
    ap.add_argument("--gaps", default=None, help="'0.6:1.1:0.1' or '0.8,1.0'; omit for courses without a gap")
    ap.add_argument("--variants", nargs="*", choices=["low", "high", "matched"], default=None,
                    help="gap patch: low (0.3) or high (0.7/0.8); matched: the whole course at 0.5 (control ground)")
    ap.add_argument("--v-caps", default=None, help="mid-layer speed caps [m/s] to sweep, '0.18,0.22' or "
                    "'0.2:0.4:0.1'; each sets the planner's and the QP's max speed on ramp and flat")
    ap.add_argument("--seeds", type=int, default=20, help="seeds 0..N-1 (20 per gap width, as decided)")
    ap.add_argument("--seed-list", type=int, nargs="*", default=None, help="explicit seeds instead of --seeds")
    ap.add_argument("--controllers", nargs="+", default=["nominal_mpc", "robust"], choices=list(CONTROLLERS))
    ap.add_argument("--time-weight", type=float, default=0.0, help="time penalty for both midlayer controllers; 0 retains fixed-duration planning")
    ap.add_argument("--timeout", type=float, default=150.0, help="simulated seconds per run")
    ap.add_argument("--wall-timeout", type=float, default=3600.0, help="wall-clock seconds before a job is killed")
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--out", default="data/batch")
    ap.add_argument("--resume", default=None, help="existing run folder: run only jobs without a result")
    ap.add_argument("--summarize", default=None, help="existing run folder: only rebuild the summary")
    ap.add_argument("--publish", default=None, help="copy the summary files to this folder (e.g. results/batch/x)")
    a = ap.parse_args()

    publish = Path(a.publish) if a.publish else None
    if a.summarize:
        return summarize(Path(a.summarize), publish)
    if a.resume:
        run_dir = Path(a.resume)
        jobs = [json.loads(p.read_text()) for p in sorted((run_dir / "jobs").glob("*.json"))]
    else:
        run_dir = Path(a.out) / datetime.now().strftime("%Y%m%d_%H%M%S")
        jobs = prepare(run_dir, a)
    run_all(jobs, run_dir, a.workers, a.wall_timeout)
    summarize(run_dir, publish)


if __name__ == "__main__":
    main()
