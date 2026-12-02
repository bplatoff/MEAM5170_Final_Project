"""Table of stage 2 end-to-end runs (task 2.6) from the run folder run_stage2.sh wrote.

    python trackA/results/stage2_26/summarize.py <run folder> <out folder>     (from the repo root)
Writes runs.csv and prints a markdown table: outcome, time to goal (overall and on the ramp), contact, clearance,
error against the plan and the tube, where the robot crossed the mid-ramp barrier, planning and QP numbers.
"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml


def ramp_window(cfg):
    """x range of the ramp in the world frame: from the end of the lower flat, along the slope's horizontal length."""
    c = cfg["course"]
    x0 = float(c["lower_flat"]["length"])
    ramp = c["ramp"]
    return x0, x0 + float(ramp["length_along_slope"]) * math.cos(math.radians(float(ramp["angle_deg"])))


def barrier_crossing(log, cfg):
    """(y min, y max) of the CoM while it is within the barrier's x extent, and the opening's y range."""
    bar = next(o for o in cfg["obstacles"] if o["id"] == "barrier")
    (cx, cy), (sx, sy) = bar["center"], bar["size"]
    p = log["base_pos"]
    inside = np.abs(p[:, 0] - cx) <= sx / 2
    top = cy + sy / 2                                    # barrier attached to the right wall (y = 0), gap to the left
    return float(p[inside, 1].min()), float(p[inside, 1].max()), (top, float(cfg["course"]["width"]))


def main(run_dir, out_dir):
    run_dir, out_dir = Path(run_dir), Path(out_dir)
    rows = []
    for f in sorted(run_dir.glob("*.json")):
        r = json.loads(f.read_text())
        cfg = yaml.safe_load(open(run_dir / "courses" / f"{Path(r['course']).stem}.yaml"))
        log = np.load(r["log"], allow_pickle=True)
        t = np.arange(len(log["base_pos"])) * float(log["sim_dt"])
        x = log["base_pos"][:, 0]
        x0, x1 = ramp_window(cfg)
        on = np.flatnonzero((x >= x0) & (x <= x1))
        y_lo, y_hi, (gap_lo, gap_hi) = barrier_crossing(log, cfg)
        rows.append(dict(
            run=f.stem, variant=r["variant"], gap=r["gap"], seed=r["seed"],
            start_x=round(r["start_pose"][0], 3), start_y=round(r["start_pose"][1], 3),
            start_yaw_deg=round(math.degrees(r["start_pose"][2]), 1), outcome=r["outcome"],
            time=round(r["time"], 2), ramp_time=round(float(t[on[-1]] - t[on[0]]), 2) if on.size else None,
            final_dist=round(r["final_dist"], 3), wall_contact_steps=r["wall_contact_steps"],
            min_bare_clearance=round(r["min_bare_clearance"], 3), max_ref_error_cm=round(100 * r["max_ref_error"], 1),
            max_ref_over_tube=round(r["max_ref_over_tube"], 2), barrier_y_min=round(y_lo, 3),
            barrier_y_max=round(y_hi, 3), opening=f"{gap_lo:.2f}-{gap_hi:.2f}", plan_T=r["plan_T"],
            plan_attempts=r["plan_attempts"], plan_clearance_cm=round(100 * r["plan_clearance"], 2),
            tube_cm=round(100 * r["tube_radius"], 1), saturated=r.get("saturated"),
            qp_fallbacks=r.get("qp_fallbacks"), qp_ms_max=round(r.get("qp_ms_max", float("nan")), 1),
            low_level_failed_solves=r["low_level_failed_solves"]))
    out_dir.mkdir(parents=True, exist_ok=True)
    with open(out_dir / "runs.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    cols = ["variant", "seed", "start_x", "start_y", "start_yaw_deg", "outcome", "time", "ramp_time", "wall_contact_steps",
            "min_bare_clearance", "max_ref_error_cm", "max_ref_over_tube", "barrier_y_min", "barrier_y_max", "plan_T",
            "plan_attempts", "qp_ms_max", "low_level_failed_solves"]
    print("| " + " | ".join(cols) + " |")
    print("|" + "---|" * len(cols))
    for r in sorted(rows, key=lambda r: (r["variant"] != "low", r["seed"])):
        print("| " + " | ".join(str(r[c]) for c in cols) + " |")


if __name__ == "__main__":
    main(*sys.argv[1:3])
