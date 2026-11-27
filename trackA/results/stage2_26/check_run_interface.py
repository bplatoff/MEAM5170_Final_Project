"""run() interface checks: one job three ways, which must give the same simulation.

    python trackA/results/stage2_26/check_run_interface.py <out dir> shim|new|prior   # one mode per process, from the
    python trackA/results/stage2_26/check_run_interface.py <out dir> compare          # repo root (the shim patches run_waypoints)

shim:  Ben's trackC.batch_sim.simulate, unmodified, except that its own build lock points at a private file: as
       written it locks the same file run()'s acquire_build_lock() then locks again, so it waits on itself forever.
new:   run(start_pose=..., path=...), the new arguments, cones fixed at 0.3.
prior: as new, plus friction_map=PriorFrictionMap() (mu_lo 0.3 everywhere, set per foot every step).
Course flat_v1, start from sample_start(seed 0), straight path to the goal, path follower, perfoot MPC.
"""
import json
import sys
from pathlib import Path

import numpy as np

COURSE = "trackC/courses/flat_v1.yaml"
TIMEOUT, V_REF = 30.0, 0.4


def setup(out):
    import yaml
    from trackA.sim.run_midlayer import prepare_course
    from trackC.course_spec import load_course_cfg
    from trackC.start_pose import sample_start
    course = prepare_course(COURSE)                       # installs the scene; plain course returned unchanged
    pose = sample_start(load_course_cfg(course), 0)
    goal = yaml.safe_load(open(course))["course"]["goal"]
    xy = np.array([[pose.x, pose.y], [float(goal[0]), float(goal[1])]])
    np.savez(out / "path.npz", xy=xy)
    return course, pose, xy


def compare(out):
    res = {m: json.loads((out / f"{m}.json").read_text()) for m in ("shim", "new", "prior")}
    logs = {m: np.load(r["log"], allow_pickle=True) for m, r in res.items()}
    for m, r in res.items():
        print(f"{m:5s}: outcome {r['outcome']}, time {float(r['time']):.3f} s, final dist "
              f"{float(r['final_dist_to_goal']):.4f} m, steps {len(logs[m]['base_pos'])}")
    for a, b in (("shim", "new"), ("new", "prior")):
        worst, other = {}, []
        for k in sorted(set(logs[a].files) & set(logs[b].files)):
            x, y = logs[a][k], logs[b][k]
            if x.dtype.kind in "fiub" and y.dtype.kind in "fiub":
                worst[k] = (float(np.max(np.abs(x.astype(float) - y.astype(float)))) if x.size else 0.0) \
                    if x.shape == y.shape else float("inf")
            else:
                other.append(k)
        timing = ("solve_time", "mpc_solve_time", "wall")
        differ = {k: v for k, v in worst.items() if v > 0 and not any(t in k for t in timing)}
        only = sorted(set(logs[a].files) ^ set(logs[b].files))
        print(f"{a} vs {b}: {len(worst)} numeric keys; base_pos max diff {worst.get('base_pos')}; differing "
              f"(timing ignored): {differ or 'none'}; non-numeric keys not compared: {other}; keys in one log only: {only}")


def main():
    out, mode = Path(sys.argv[1]), sys.argv[2]
    out.mkdir(parents=True, exist_ok=True)
    if mode == "compare":
        return compare(out)
    course, pose, xy = setup(out)
    if mode == "shim":
        import trackC.batch_sim as batch_sim
        batch_sim.BUILD_LOCK = out / "shim_private.lock"   # see the docstring: the shared file would deadlock
        job = dict(start_pose=dict(x=pose.x, y=pose.y, yaw=pose.yaw), plan_file=str(out / "path.npz"),
                   course_file=course, v_ref=V_REF, timeout=TIMEOUT, log_dir=str(out / "logs"), cone_mu=0.3, id="shim")
        summary = batch_sim.simulate(job)
    else:
        from trackA.sim.run_waypoints import run
        fmap = None
        if mode == "prior":
            from trackC.friction_map import PriorFrictionMap
            fmap = PriorFrictionMap()
        summary = run(course, v_ref=V_REF, timeout=TIMEOUT, render=False, log_dir=str(out / "logs"), plot=False,
                      mpc_kind="perfoot", mu_feet=[0.3] * 4, tag=mode, start_pose=(pose.x, pose.y, pose.yaw), path=xy,
                      friction_map=fmap)
    (out / f"{mode}.json").write_text(json.dumps(summary, indent=1, default=str))


if __name__ == "__main__":
    main()
