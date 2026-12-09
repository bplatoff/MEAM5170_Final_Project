"""Poster figures from a batch run's runs.csv, plus the footprint diagram. Each is drawn at the size of its box on
the 40 x 30 in poster, so font sizes are printed sizes (24 pt and up).

    python -m trackC.poster_results results/batch/r1_plan_b/runs.csv --out-dir results/batch/r1_plan_b

writes
    p2_footprint.png   robot box, three circles, safety margin and the robust envelope (tube + heading), 11.4 x 3.25 in
    p3_slips.png       slips per run, nominal vs robust, by friction patch, gaps both controllers ran, 11.4 x 5.45 in
    p4_time.png        time to goal vs gap, nominal vs robust, with the gaps robust declines to plan, 11.4 x 6.0 in
    p5_pyramid.png     friction limit per foot (circle, old 4-face square, 16-face polygon) and the falls and contacts
                       before and after, from Jacob's pushed runs (PYRAMID_RESULTS), 11.4 x 4.35 in
"""
import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402

from planning.robot_footprint import three_circle_parameters  # noqa: E402
from trackC.start_pose import (HEADING_ALLOWANCE, PLAN_SAFETY_MARGIN, ROBOT_LENGTH, ROBOT_WIDTH,  # noqa: E402
                               ROBUST_TUBE_RADIUS)

FONT_PT = 24
RED, NAVY, GREY, DARK = "#95001A", "#0B1F5C", "#9CA3AF", "#374151"
COLORS = {"nominal": RED, "robust": NAVY}
PATCHES = (("low", "μ 0.3 patch"), ("high", "μ 0.7–0.8 patch"))


# Jacob's same-seed comparison, 4-face -> 16-face pyramid, 8 runs each with 1.25 m/s^2 sideways pushes on
# midlayer_test_v1 (trackA/results/friction_limits/full_batch_16f_nodelta/comparison.md):
# QP carried: falls 4 -> 0; QP measured: runs with contact 2 -> 0.
PYRAMID_RESULTS = (("falls", 4, 0), ("wall contacts", 2, 0))
PYRAMID_RUNS = 8


def load_runs(path):
    rows = list(csv.DictReader(open(path)))
    for r in rows:
        for k in ("gap", "slips", "time_to_goal"):
            r[k] = float(r[k]) if r.get(k) not in (None, "", "None") else None
    return rows


def style():
    plt.rcParams.update({"font.size": FONT_PT, "axes.linewidth": 2, "xtick.major.width": 2, "ytick.major.width": 2,
                         "xtick.major.size": 8, "ytick.major.size": 8})


def footprint(out):
    """Robot box, its three circles, the circles with the safety margin, and the robust envelope the planner keeps
    clear of obstacles (circle + margin + tube + heading allowance), drawn to scale."""
    from shapely.geometry import Point
    from shapely.ops import unary_union
    offsets, r = three_circle_parameters(ROBOT_LENGTH, ROBOT_WIDTH)
    r_safe = r + PLAN_SAFETY_MARGIN
    r_env = r_safe + ROBUST_TUBE_RADIUS + HEADING_ALLOWANCE
    style()
    fig = plt.figure(figsize=(11.4, 3.25))
    ax = fig.add_axes((0.0, 0.0, 0.40, 1.0))
    union = lambda rad: unary_union([Point(o, 0).buffer(rad, 128) for o in offsets])  # noqa: E731
    env, safe = union(r_env), union(r_safe)
    ax.fill(*env.exterior.xy, color=NAVY, alpha=0.18, lw=0)
    ax.plot(*env.exterior.xy, color=NAVY, lw=3, ls=(0, (5, 3)))
    ax.fill(*safe.exterior.xy, color=GREY, alpha=0.55, lw=0)
    for o in offsets:
        ax.add_patch(plt.Circle((o, 0), r, fill=False, ec=DARK, lw=2))
    ax.add_patch(plt.Rectangle((-ROBOT_LENGTH / 2, -ROBOT_WIDTH / 2), ROBOT_LENGTH, ROBOT_WIDTH, fc="#1F2937",
                               ec="none"))
    x_end = offsets.max() + r_env
    ax.annotate("", xy=(offsets.max(), 0), xytext=(x_end, 0),
                arrowprops=dict(arrowstyle="<->", color=NAVY, lw=2.5, shrinkA=0, shrinkB=0))
    ax.text(0.5 * (offsets.max() + x_end) - 0.2, -r_safe - 0.06, f"R {r_env:.2f} m", color=NAVY, ha="center",
            va="top", fontsize=FONT_PT)
    ax.set_xlim(-x_end - 0.03, x_end + 0.03)
    ax.set_ylim(-r_env - 0.03, r_env + 0.03)
    ax.set_aspect("equal")
    ax.axis("off")
    rows = [
        (Patch(fc="#1F2937"), f"robot {ROBOT_LENGTH:.2f} × {ROBOT_WIDTH:.2f} m"),
        (Line2D([], [], color=DARK, lw=2, marker="o", ms=20, mfc="none", ls="none"),
         f"3 circles, r {r:.2f} m"),
        (Patch(fc=GREY, alpha=0.55), f"+ safety margin {100 * PLAN_SAFETY_MARGIN:.0f} cm"),
        (Patch(fc=NAVY, alpha=0.18, ec=NAVY, ls="--", lw=2),
         f"+ tube {100 * ROBUST_TUBE_RADIUS:.0f} cm + heading {100 * HEADING_ALLOWANCE:.0f} cm"),
    ]
    fig.legend([h for h, _ in rows], [t for _, t in rows], loc="center left", bbox_to_anchor=(0.42, 0.5),
               frameon=False, fontsize=FONT_PT, handlelength=1.3, labelspacing=0.35)
    fig.text(0.42 + 0.012, 0.04, f"clear width needed: {2 * r_env:.2f} m", fontsize=FONT_PT, color=NAVY)
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def slips(rows, out, min_gap):
    """Median slips per run (bars) and range (whiskers), nominal vs robust, per friction patch, on the gaps both
    controllers ran (>= min_gap), counting runs that reached the goal."""
    style()
    fig, ax = plt.subplots(figsize=(11.4, 5.45))
    width = 0.36
    for pi, (variant, _) in enumerate(PATCHES):
        for ci, ctrl in enumerate(("nominal", "robust")):
            s = np.array([r["slips"] for r in rows if r["controller"] == ctrl and r["variant"] == variant
                          and r["outcome"] == "success" and r["gap"] >= min_gap - 1e-9])
            x = pi + (ci - 0.5) * width
            med = float(np.median(s))
            ax.bar(x, med, width * 0.92, color=COLORS[ctrl])
            ax.errorbar(x, med, yerr=[[med - s.min()], [s.max() - med]], color="#111111", lw=2.5, capsize=10,
                        capthick=2.5)
            ax.text(x, s.max() + 4, f"{med:.0f}", ha="center", va="bottom", fontsize=FONT_PT, weight="bold",
                    color=COLORS[ctrl])
    ax.set_xticks(range(len(PATCHES)), [lab for _, lab in PATCHES])
    ax.set_ylabel("slips per run")
    ax.set_ylim(0, 175)
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend([Patch(fc=RED), Patch(fc=NAVY)], ["nominal", "robust"], loc="upper right", frameon=False,
              fontsize=FONT_PT)
    fig.tight_layout()
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def time_to_goal(rows, out):
    """Median time to goal (markers, lines) and range (whiskers) per gap; gaps where robust had no plan are marked."""
    style()
    fig, ax = plt.subplots(figsize=(11.4, 6.0))
    gaps = sorted({r["gap"] for r in rows})
    xs = np.arange(len(gaps))
    styles = {"low": ("-", "o"), "high": ((0, (4, 2)), "s")}
    for ctrl in ("nominal", "robust"):
        for variant, lab in PATCHES:
            ls, mk = styles[variant]
            med, lo, hi, x_ok = [], [], [], []
            for gi, g in enumerate(gaps):
                t = [r["time_to_goal"] for r in rows if r["controller"] == ctrl and r["variant"] == variant
                     and r["gap"] == g and r["outcome"] == "success"]
                if t:
                    x_ok.append(gi + (0.06 if variant == "high" else -0.06))
                    med.append(np.median(t))
                    lo.append(np.median(t) - min(t))
                    hi.append(max(t) - np.median(t))
            ax.errorbar(x_ok, med, yerr=[lo, hi], color=COLORS[ctrl], ls=ls, marker=mk, ms=13, lw=3, capsize=7,
                        capthick=2)

    no_plan = [gi for gi, g in enumerate(gaps)
               if any(r["controller"] == "robust" and r["gap"] == g and r["outcome"] == "no_feasible_plan"
                      for r in rows)]
    for gi in no_plan:                                  # robust declined to plan: marked at its usual time
        ax.plot(gi, 66, marker="X", ms=26, color=NAVY, ls="none")
        ax.annotate("robust: no feasible plan", xy=(gi, 66), xytext=(gi + 0.35, 92), color=NAVY, ha="left",
                    va="center", fontsize=FONT_PT,
                    arrowprops=dict(arrowstyle="-|>", color=NAVY, lw=2.5, mutation_scale=28, shrinkA=4, shrinkB=16,
                                    relpos=(0.0, 0.5)))
    ax.set_xticks(xs, [f"{g:.2f}" for g in gaps])
    ax.set_xlim(-0.3, len(gaps) - 0.7)
    handles = [Line2D([], [], color=RED, lw=6), Line2D([], [], color=NAVY, lw=6),
               Line2D([], [], color=DARK, ls="-", marker="o", ms=13, lw=3),
               Line2D([], [], color=DARK, ls=(0, (4, 2)), marker="s", ms=13, lw=3)]
    labels = ["nominal", "robust", PATCHES[0][1], PATCHES[1][1]]
    ax.set_xlabel("mid-ramp gap [m]")
    ax.set_ylabel("time to goal [s]")
    ax.set_ylim(0, 105)
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(handles, labels, loc="lower center", ncol=2, frameon=False, fontsize=FONT_PT, handlelength=2.2,
              columnspacing=1.5, borderaxespad=0.2)
    fig.tight_layout()
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def pyramid(out):
    """Left: one foot's friction limit seen from above, in units of mu * normal force: the true limit (circle), the old
    4-face pyramid (square, corners at 1.41 mu) and the 16-face pyramid (inscribed, at least cos(pi/16) = 0.98 mu).
    Right: falls and wall contacts before and after (PYRAMID_RESULTS)."""
    style()
    fig = plt.figure(figsize=(11.4, 4.35))
    from shapely.geometry import Point, box
    ax = fig.add_axes((0.005, 0.0, 0.40, 1.0))
    th = np.linspace(0, 2 * np.pi, 400)
    over = box(-1, -1, 1, 1).difference(Point(0, 0).buffer(1.0, 256))     # allowed by 4 faces, beyond the ground
    for poly in over.geoms:
        ax.fill(*poly.exterior.xy, fc="white", ec=DARK, hatch="///", lw=0)
    ax.fill(np.cos(th), np.sin(th), color=NAVY, alpha=0.18, lw=0)
    k = np.arange(17) * 2 * np.pi / 16
    ax.plot(np.cos(k), np.sin(k), color=NAVY, lw=4)
    ax.plot([-1, 1, 1, -1, -1], [-1, -1, 1, 1, -1], color=DARK, lw=3, ls=(0, (5, 3)))
    ax.annotate("", xy=(1, 1), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color=DARK, lw=2.5,
                                                               mutation_scale=26, shrinkA=0, shrinkB=0))
    ax.text(-0.12, 0.45, "1.41 \u03bc", fontsize=FONT_PT, ha="center", va="center", color=DARK)
    ax.legend([Line2D([], [], color=DARK, lw=3, ls=(0, (5, 3))), Line2D([], [], color=NAVY, lw=4),
               Patch(fc="white", ec=DARK, hatch="///")],
              ["4 faces", "16 faces \u2248 true \u03bc", "slips"], loc="lower center", bbox_to_anchor=(0.5, 0.0),
              ncol=1, frameon=False, fontsize=FONT_PT, handlelength=1.4, labelspacing=0.2, borderaxespad=0.0)
    ax.set_xlim(-1.08, 1.08)
    ax.set_ylim(-2.4, 1.08)
    ax.set_aspect("equal")
    ax.axis("off")

    bx = fig.add_axes((0.50, 0.402, 0.49, 0.48))      # bottom and top in line with the square on the left
    width = 0.36
    for i, (name, before, after) in enumerate(PYRAMID_RESULTS):
        for j, (n, color) in enumerate(((before, GREY), (after, NAVY))):
            x = i + (j - 0.5) * width
            bx.bar(x, max(n, 0.05), width * 0.92, color=color, ec=DARK if j == 0 else NAVY, lw=2)
            bx.text(x, n + 0.15, f"{n}", ha="center", va="bottom", fontsize=FONT_PT, weight="bold",
                    color=DARK if j == 0 else NAVY)
    bx.set_xticks(range(len(PYRAMID_RESULTS)), [name for name, _, _ in PYRAMID_RESULTS])
    bx.set_ylim(0, 5.2)
    bx.set_yticks([0, 2, 4])
    bx.set_ylabel(f"of {PYRAMID_RUNS} runs")
    bx.spines[["top", "right"]].set_visible(False)
    bx.set_title("1.25 m/s\u00b2 sideways pushes", fontsize=FONT_PT, pad=12)
    fig.legend([Patch(fc=GREY, ec=DARK, lw=2), Patch(fc=NAVY)], ["4 faces", "16 faces"], loc="center",
               bbox_to_anchor=(0.745, 0.12), ncol=2, frameon=False, fontsize=FONT_PT, handlelength=1.2,
               columnspacing=2.0)
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs_csv")
    ap.add_argument("--out-dir", default=".")
    ap.add_argument("--min-gap", type=float, default=None,
                    help="slips figure: smallest gap to count (default: smallest gap robust planned)")
    a = ap.parse_args()
    rows = load_runs(a.runs_csv)
    out = Path(a.out_dir)
    min_gap = a.min_gap or min(r["gap"] for r in rows if r["controller"] == "robust" and r["outcome"] == "success")
    for f in (footprint(out / "p2_footprint.png"), slips(rows, out / "p3_slips.png", min_gap),
              time_to_goal(rows, out / "p4_time.png"), pyramid(out / "p5_pyramid.png")):
        print(f"saved {f}")


if __name__ == "__main__":
    main()
