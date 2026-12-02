"""Poster figure 1 (P1): plan view of a course at the size it prints, optionally with one run's tube on it.

    python -m trackC.poster_course trackC/courses/mixed_v1.yaml --out p1_course.png
    python -m trackC.poster_course trackC/courses/mixed_v1.yaml --log data/batch/<run>/results/<robust job>.json

The figure is drawn at its printed size (11.4 x 4.3 in, the P1 box on the 40 x 30 in poster), so every font size is
the printed size: all text is 24 pt or larger. Friction is shown by class with unseeded values (0.3 / 0.5 / 0.8),
so one picture stands for every seed; --seed draws a seed's values instead.

--log takes a batch result file of a `robust` (mid-layer) run. It draws the run's planned CoM path (dashed), the
tube the plan was inflated by around it (shaded, +-r), and the CoM path the robot actually walked (solid). The gap,
variant and seed of that run are used unless given. The tube bounds the CoM's distance from the planned path; the
planner kept obstacles a further circle radius + safety margin away, so the band does not reach the posts.
"""
import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Patch, Rectangle  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

from trackC.terrain_gen import build, triangulate  # noqa: E402

SIZE_IN = (11.4, 4.3)
FONT_PT = 24
NAVY = "#0B1F5C"
FRICTION_STYLE = (                        # (upper bound of the bucket, color, legend label)
    (0.35, "#9CC8F0", "μ 0.3"),
    (0.65, "#F2F2EE", "0.4–0.6"),
    (1.00, "#D9C49A", "0.7–0.8"),
)
WALL, OBSTACLE, START, GOAL = "#6B7280", "#1F2937", "#15803D", "#D4A000"


def friction_color(mu):
    return next(c for top, c, _ in FRICTION_STYLE if mu <= top)


def load_run(path):
    """A batch result JSON -> (result dict, log arrays, plan arrays)."""
    result = json.loads(Path(path).read_text())
    if result.get("plan_file") is None or result.get("log") is None:
        raise SystemExit(f"{path} has no plan_file or log: --log needs a finished `robust` (mid-layer) run")
    return result, np.load(result["log"], allow_pickle=True), np.load(result["plan_file"])


def label(ax, text, x, y):
    """A 24 pt label just outside the wall, centered on the feature's x."""
    ax.text(x, y, text, ha="center", va="center", fontsize=FONT_PT)


def draw(config, out, seed=None, gap=None, variant=None, run=None):
    _, info = build(config, seed, gap=gap, variant=variant)
    cfg, course, mu = info["cfg"], info["course"], info["mu"]
    plt.rcParams.update({"font.size": FONT_PT})
    fig = plt.figure(figsize=SIZE_IN)
    ax = fig.add_axes((0.0, 0.0, 1.0, 1.0))

    for sid, _, shape in info["pieces"]:                    # terrain, by friction bucket, no triangle edges
        for tri in triangulate(shape):
            ax.add_patch(plt.Polygon(tri, closed=True, fc=friction_color(mu[sid]), ec=friction_color(mu[sid]),
                                     lw=0.3))
    t = cfg["course"]["walls"]["thickness"]
    for yw in (course.y1, course.y0 - t):
        ax.add_patch(Rectangle((course.x0 - t, yw), course.x3 - course.x0 + 2 * t, t, color=WALL))
    for xw in (course.x0 - t, course.x3):
        ax.add_patch(Rectangle((xw, course.y0 - t), t, course.width + 2 * t, color=WALL))
    for xc in (course.x1, course.x2):                       # ramp creases
        ax.plot([xc, xc], [course.y0, course.y1], color="#6B7280", ls=(0, (4, 3)), lw=2)
    for o in cfg.get("obstacles", []):
        (x, y), (L, W) = o["center"], o["size"]
        ax.add_patch(Rectangle((x - L / 2, y - W / 2), L, W, color=OBSTACLE))

    z = cfg["course"]["start_zone"]
    ax.add_patch(Rectangle((z["x"][0], z["y"][0]), z["x"][1] - z["x"][0], z["y"][1] - z["y"][0], fill=False,
                           ec=START, ls=(0, (3, 2)), lw=3))
    gx, gy = cfg["course"]["goal"]
    ax.plot(gx, gy, "*", color=GOAL, ms=30, mec="#5C4500", mew=1.5, zorder=6)

    handles = [Patch(fc=c, ec="#9CA3AF", label=lab) for _, c, lab in FRICTION_STYLE]
    if run is not None:
        from shapely.geometry import LineString
        result, log, plan = run
        r = float(plan["tube_radius"])
        band = LineString(plan["xy"]).buffer(r)
        polys = getattr(band, "geoms", [band])
        for poly in polys:
            ax.fill(*poly.exterior.xy, color=NAVY, alpha=0.18, lw=0, zorder=3)
        ax.plot(plan["xy"][:, 0], plan["xy"][:, 1], color=NAVY, ls=(0, (5, 3)), lw=2, zorder=4)
        pos = np.asarray(log["base_pos"])
        ax.plot(pos[:, 0], pos[:, 1], color=NAVY, lw=3, zorder=5)
        handles += [Patch(fc=NAVY, alpha=0.18, label=f"tube ±{100 * r:.0f} cm"),
                    Line2D([], [], color=NAVY, lw=3, label="robot")]

    # Labels above the course (gateway, gap, ramp, passage); legend below; start zone, barrier and goal
    # labelled on empty floor inside. The y range makes 1 m the same length on both axes at exactly SIZE_IN.
    x_lo, x_hi = course.x0 - t - 0.02, course.x3 + t + 0.02
    y_lo = course.y0 - t - 0.62
    y_hi = y_lo + (x_hi - x_lo) * SIZE_IN[1] / SIZE_IN[0]
    above, below = course.y1 + t + 0.27, course.y0 - t - 0.3
    posts = {o["id"]: o for o in cfg.get("obstacles", [])}
    if "gate_left" in posts:
        label(ax, "gateway", posts["gate_left"]["center"][0], above)
    if "pass_left" in posts:
        label(ax, "passage", posts["pass_left"]["center"][0], above)
    g = cfg.get("mid_ramp_gap")
    if g:
        y_edge = course.y1 - g["gap"]
        ax.annotate("", xy=(g["x"], course.y1), xytext=(g["x"], y_edge),
                    arrowprops=dict(arrowstyle="<->", color="#111827", lw=2.5, shrinkA=0, shrinkB=0), zorder=6)
        label(ax, f"{g['gap']:.2f} m", g["x"], above)
        b = posts.get("barrier")
        if b:                                                # on the floor just past the barrier's free end
            ax.text(b["center"][0] + b["size"][0] / 2 + 0.15, 0.5 * (course.y0 + y_edge - 0.5), "barrier",
                    ha="left", va="center", fontsize=FONT_PT)
    ax.text(np.mean(z["x"]) + 0.15, 0.5 * (z["y"][1] + course.y1), "start zone", ha="center", va="center",
            fontsize=FONT_PT)
    ax.text(gx, gy + 1.2, "goal", ha="center", va="center", fontsize=FONT_PT)
    if g and "pass_left" in posts:                          # top row, between the gap and passage labels
        label(ax, "10° ramp", 0.5 * (g["x"] + posts["pass_left"]["center"][0]), above)
    else:
        label(ax, "10° ramp", (course.x1 + course.x2) / 2, below)

    ax.legend(handles=handles, loc="lower left", bbox_to_anchor=(0.0, 0.0), ncol=len(handles), frameon=False,
              fontsize=FONT_PT, handlelength=1.1, handletextpad=0.4, columnspacing=1.0, borderaxespad=0.05)
    ax.set_xlim(x_lo, x_hi)
    ax.set_ylim(y_lo, y_hi)
    ax.axis("off")
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("config")
    ap.add_argument("--seed", type=int, default=None, help="friction draw (default: unseeded class values)")
    ap.add_argument("--gap", type=float, default=None)
    ap.add_argument("--variant", choices=["low", "high"], default=None)
    ap.add_argument("--log", default=None, help="batch result JSON of a robust run: draw its plan, tube and path")
    ap.add_argument("--out", default="p1_course.png")
    a = ap.parse_args()
    run = None
    if a.log:
        run = load_run(a.log)
        result = run[0]
        a.gap = a.gap if a.gap is not None else result.get("gap")
        a.variant = a.variant or result.get("variant")
    print(f"saved {draw(a.config, a.out, a.seed, a.gap, a.variant, run)}")


if __name__ == "__main__":
    main()
