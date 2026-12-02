"""Poster figure P4: how far a robust (mid-layer) run strayed from its planned path, against the tube it was given.

    python -m trackC.poster_tube data/batch/<run>/results/robust_low_g1.35_s000.json --out p4_tube.png
    python -m trackC.poster_tube <result A>.json <result B>.json --labels "low patch" "high patch"

Plots the distance of the robot's CoM from the planned path (the mid layer's mid_ref_error) over time, and the tube
radius the plan was inflated by as a dashed line: the robot stays safe while the curve is under the line. Shaded
bands mark when the CoM is passing the gateway, the mid-ramp gap and the passage. Drawn at its printed size
(11.4 x 6.0 in, the P4 box), so all text is 24 pt or larger.
"""
import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

SIZE_IN = (11.4, 6.0)
FONT_PT = 24
NAVY, RED = "#0B1F5C", "#95001A"
STYLES = ((NAVY, "-"), (NAVY, (0, (1.5, 1))), ("#4A6FA5", "-"))
OBSTACLE_ROWS = (("gate", "gateway"), ("barrier", "gap"), ("pass", "passage"))
NEAR = 0.6                  # [m] the CoM counts as passing an obstacle row within this distance along x


def load(result_path):
    path = Path(result_path)
    result = json.loads(path.read_text())
    if result.get("log") is None or result.get("plan_tube") is None:
        raise SystemExit(f"{path} is not a finished robust (mid-layer) run")
    log = np.load(result["log"], allow_pickle=True)
    course_file = path.parent.parent / "courses" / f"{result['id']}.yaml"
    cfg = yaml.safe_load(course_file.read_text()) if course_file.exists() else None
    return result, log, cfg


def passing_intervals(t, x, cfg):
    """[(label, t_start, t_end)] while the CoM is within NEAR of each obstacle row, first pass only."""
    out = []
    for prefix, name in OBSTACLE_ROWS:
        xs = [o["center"][0] for o in cfg.get("obstacles", []) if o["id"].startswith(prefix)]
        if not xs:
            continue
        inside = np.flatnonzero(np.abs(x - np.mean(xs)) <= NEAR)
        if inside.size:
            run_end = inside[np.flatnonzero(np.diff(inside) > 1)[0]] if np.any(np.diff(inside) > 1) else inside[-1]
            out.append((name, t[inside[0]], t[run_end]))
    return out


def draw(results, labels, out):
    plt.rcParams.update({"font.size": FONT_PT})
    fig, ax = plt.subplots(figsize=SIZE_IN)
    tubes, t_max, peak = set(), 0.0, 0.0
    for k, ((result, log, cfg), lab) in enumerate(zip(results, labels)):
        t = np.asarray(log["t"]) - float(log["t"][0])
        err = 100 * np.asarray(log["mid_ref_error"], dtype=float)
        color, ls = STYLES[k % len(STYLES)]
        ax.plot(t, err, color=color, ls=ls, lw=3, label=lab)
        tubes.add(round(100 * float(result["plan_tube"]), 1))
        t_max, peak = max(t_max, t[-1]), max(peak, err.max())
        if k == 0 and cfg is not None:
            for name, t0, t1 in passing_intervals(t, np.asarray(log["base_pos"])[:, 0], cfg):
                ax.axvspan(t0, t1, color="#E5E7EB", zorder=0)
                ax.text(0.5 * (t0 + t1), 1.0, name, transform=ax.get_xaxis_transform(), ha="center", va="bottom",
                        fontsize=FONT_PT)
    for r in sorted(tubes):
        ax.axhline(r, color=RED, ls=(0, (6, 3)), lw=3)
        ax.text(t_max, r, f"tube r = {r:.0f} cm", color=RED, ha="right", va="bottom", fontsize=FONT_PT)
    ax.set_xlim(0, t_max)
    ax.set_ylim(0, 1.15 * max(max(tubes), peak))
    ax.set_xlabel("time [s]")
    ax.set_ylabel("distance from plan [cm]")
    ax.spines[["top", "right"]].set_visible(False)
    ax.tick_params(width=2, length=8)
    if len(results) > 1 or labels[0]:
        ax.legend(frameon=False, loc="center right", fontsize=FONT_PT)
    fig.tight_layout()
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("results", nargs="+", help="batch result JSON(s) of robust runs")
    ap.add_argument("--labels", nargs="*", default=None, help="legend label per run (default: none for one run)")
    ap.add_argument("--out", default="p4_tube.png")
    a = ap.parse_args()
    labels = a.labels or ([""] if len(a.results) == 1 else [Path(r).stem for r in a.results])
    for result, _, _ in (runs := [load(r) for r in a.results]):
        print(f"{result['id']}: path error / tube median {result.get('ref_tube_used_median', float('nan')):.2f}, "
              f"worst {result.get('ref_tube_used_max', float('nan')):.2f}, outcome {result['outcome']}")
    print(f"saved {draw(runs, labels, a.out)}")


if __name__ == "__main__":
    main()
