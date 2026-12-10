"""Report for the overnight speed sweep: nominal vs nominal_mpc vs robust, and the fixed-margin baselines, against the
mid layer's speed cap, on the ramp course and its flat copy.

    python -m trackC.sweep_report data/sweep/ramp/<stamp> data/sweep/flat/<stamp> --out data/sweep/report

Reads every run folder's results/*.json (trackC.batch writes them; runs still in progress are fine: whatever has a
result is used). Writes to --out:

  sweep_runs.csv       one row per run, with the course added
  sweep_report.md      one table row per course, ground, cap and controller
  drift_vs_speed.png   worst cross-track drift from the planned path per run, with robust's tube and the 5 / 10 / 20 cm
                       margins as lines: the tube only matters where drift lands between the margin and the tube
  lag_vs_speed.png     worst along-track lag (behind the plan's schedule), the part of tracking error that costs time
  outcomes_vs_speed.png  success / collision / fall / timeout / no plan per controller and cap
  clipping_vs_speed.png  share of clipped velocity commands; runs outside robust's disturbance model are marked x
  margin_curve.png     low ground: collisions and time to goal against the margin each controller plans with
                       (nominal_mpc 5 cm, margin10, margin20, robust 5 cm + tube), one line per cap
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

CTRL_ORDER = ("nominal", "nominal_mpc", "margin10", "margin20", "robust")
COLORS = {"nominal": "#95001A", "nominal_mpc": "#D1495B", "margin10": "#E9A23B", "margin20": "#7A9E3B",
          "robust": "#0B1F5C"}
OUTCOMES = (("success", "#2F855A"), ("collision", "#4B5563"), ("fall", "#9CA3AF"), ("timeout", "#D1D5DB"),
            ("no_feasible_plan", "#F3F4F6"), ("crashed", "#FFFFFF"))
ROBUST_TUBE = 0.372855          # constant_tube_radius(mu_plan 0.5, mu_lo 0.3, r0 0.21); the runs record their own
MARGINS = {"nominal": 0.05, "nominal_mpc": 0.05, "margin10": 0.10, "margin20": 0.20}
KEYS = ("course", "id", "controller", "v_cap", "variant", "gap", "seed", "outcome", "time_to_goal", "collision_steps",
        "body_clearance", "circle_slack", "plan_T", "plan_speed_max", "achieved_speed_mean", "cross_track_max",
        "cross_track_p95", "lag_max", "lag_p95", "ref_error_max", "drift_over_tube", "drift_over_margin",
        "cmd_saturated_fraction", "longest_saturated_s", "max_disturbance_pnorm", "r_w_pnorm",
        "disturbance_exceedance_fraction", "tube_exceedances", "model_label", "slips", "duration_fallback",
        "metrics_tube", "plan_failure", "error")


def load(run_dirs):
    rows = []
    for d in map(Path, run_dirs):
        manifest = json.loads((d / "manifest.json").read_text())
        course = Path(manifest["course"]).stem
        for p in sorted((d / "results").glob("*.json")):
            r = json.loads(p.read_text())
            r["course"] = course
            rows.append(r)
    if not rows:
        raise SystemExit("no results yet in " + ", ".join(map(str, run_dirs)))
    return rows


def panels(rows):
    """(course, variant) pairs present, ramp course first, low ground before matched."""
    keys = sorted({(r["course"], r.get("variant") or "-") for r in rows},
                  key=lambda k: ("flat" in k[0], {"low": 0, "matched": 1}.get(k[1], 2), k))
    return keys


def ctrls_in(rows):
    return [c for c in CTRL_ORDER if any(r["controller"] == c for r in rows)] + \
        sorted({r["controller"] for r in rows} - set(CTRL_ORDER))


def _num(v):
    return None if v is None or v != v else float(v)


def mean(vals):
    vals = [v for v in map(_num, vals) if v is not None]
    return float(np.mean(vals)) if vals else None


def fig_grid(n, plt, height=3.6):
    fig, axes = plt.subplots(1, n, figsize=(5.2 * n, height), squeeze=False)
    return fig, axes[0]


def scatter_vs_speed(rows, key, ylabel, fname, out, plt, lines=()):
    keys = panels(rows)
    ctrls = ctrls_in(rows)
    fig, axes = fig_grid(len(keys), plt)
    for ax, (course, variant) in zip(axes, keys):
        sub = [r for r in rows if (r["course"], r.get("variant") or "-") == (course, variant)]
        caps = sorted({r["v_cap"] for r in sub if r.get("v_cap") is not None})
        step = min(np.diff(caps)) if len(caps) > 1 else 0.05
        for ci, c in enumerate(ctrls):
            dx = (ci - (len(ctrls) - 1) / 2) * step * 0.12
            pts = [(r["v_cap"] + dx, _num(r.get(key)), r["outcome"]) for r in sub
                   if r["controller"] == c and r.get("v_cap") is not None and _num(r.get(key)) is not None]
            if not pts:
                continue
            for x, y, o in pts:
                ax.plot(x, y, "o" if o == "success" else "X", ms=6 if o == "success" else 8, color=COLORS.get(c, "k"),
                        alpha=0.85, mfc=COLORS.get(c, "k") if o == "success" else "none")
            m = [(cap + dx, mean([r.get(key) for r in sub if r["controller"] == c and r.get("v_cap") == cap]))
                 for cap in caps]
            m = [(x, y) for x, y in m if y is not None]
            ax.plot(*zip(*m), "-", color=COLORS.get(c, "k"), lw=1.5, label=c)
        for y, lab, ls in lines:
            ax.axhline(y, color="0.4", ls=ls, lw=1)
            ax.annotate(lab, (1.0, y), xycoords=("axes fraction", "data"), ha="right", va="bottom", fontsize=7,
                        color="0.3")
        ax.set_title(f"{course}, {variant} ground", fontsize=10)
        ax.set_xlabel("speed cap [m/s]")
        ax.set_ylabel(ylabel)
        ax.grid(alpha=0.3)
    from matplotlib.lines import Line2D
    handles = [Line2D([], [], color=COLORS.get(c, "k"), marker="o", label=c) for c in ctrls]
    fig.legend(handles=handles, loc="upper center", ncol=len(handles), fontsize=8, frameon=False,
               title="o completed, x failed (or, on the clipping plot, outside the disturbance model)", title_fontsize=7)
    fig.tight_layout(rect=(0, 0, 1, 0.86))
    fig.savefig(out / fname, dpi=150)
    plt.close(fig)


def outcomes_vs_speed(rows, out, plt):
    keys = panels(rows)
    ctrls = ctrls_in(rows)
    fig, axes = fig_grid(len(keys), plt, height=4.0)
    for ax, (course, variant) in zip(axes, keys):
        sub = [r for r in rows if (r["course"], r.get("variant") or "-") == (course, variant)]
        caps = sorted({r["v_cap"] for r in sub if r.get("v_cap") is not None})
        width = 0.8 / max(1, len(ctrls))
        for ci, c in enumerate(ctrls):
            for k, cap in enumerate(caps):
                rs = [r for r in sub if r["controller"] == c and r.get("v_cap") == cap]
                if not rs:
                    continue
                x, bottom = k + (ci - (len(ctrls) - 1) / 2) * width, 0
                for o, color in OUTCOMES:
                    n = sum(r["outcome"] == o for r in rs)
                    if n:
                        ax.bar(x, n, width * 0.9, bottom=bottom, color=color, edgecolor="#111111", lw=0.6)
                        bottom += n
                ax.bar(x, bottom, width * 0.9, fill=False, edgecolor=COLORS.get(c, "k"), lw=2.5)
        ax.set_xticks(range(len(caps)), [f"{c:.2f}" for c in caps])
        ax.set_xlabel("speed cap [m/s]")
        ax.set_ylabel("runs")
        ax.set_title(f"{course}, {variant} ground", fontsize=10)
    from matplotlib.patches import Patch
    handles = [Patch(fill=False, edgecolor=COLORS.get(c, "k"), lw=2.5, label=c) for c in ctrls]
    handles += [Patch(facecolor=color, edgecolor="#111111", label=o.replace("_", " ")) for o, color in OUTCOMES]
    fig.legend(handles=handles, loc="upper center", ncol=6, fontsize=7, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.88))
    fig.savefig(out / "outcomes_vs_speed.png", dpi=150)
    plt.close(fig)


def margin_curve(rows, out, plt):
    sub = [r for r in rows if (r.get("variant") or "-") == "low" and r["controller"] in ("nominal_mpc", "margin10",
                                                                                         "margin20", "robust")]
    if not sub:
        return
    courses = sorted({r["course"] for r in sub}, key=lambda c: "flat" in c)
    fig, axes = plt.subplots(2, len(courses), figsize=(5.2 * len(courses), 6.4), squeeze=False)
    for j, course in enumerate(courses):
        cs = [r for r in sub if r["course"] == course]
        caps = sorted({r["v_cap"] for r in cs if r.get("v_cap") is not None})
        cmap = plt.get_cmap("viridis")
        for k, cap in enumerate(caps):
            pts = []
            for c in ("nominal_mpc", "margin10", "margin20", "robust"):
                rs = [r for r in cs if r["controller"] == c and r.get("v_cap") == cap]
                if not rs:
                    continue
                tube = mean([r.get("metrics_tube") for r in rs]) or ROBUST_TUBE
                m = MARGINS.get(c, 0.05 + tube)
                fail = sum(r["outcome"] in ("collision", "fall") for r in rs) / len(rs)
                t = mean([r.get("time_to_goal") for r in rs if r["outcome"] == "success"])
                pts.append((m, fail, t, c))
            if not pts:
                continue
            color = cmap(k / max(1, len(caps) - 1))
            axes[0][j].plot([p[0] for p in pts], [p[1] for p in pts], "o-", color=color, label=f"cap {cap:.2f}")
            tp = [(p[0], p[2]) for p in pts if p[2] is not None]
            if tp:
                axes[1][j].plot(*zip(*tp), "o-", color=color, label=f"cap {cap:.2f}")
        axes[0][j].set_title(f"{course}, low ground", fontsize=10)
        axes[0][j].set_ylabel("collision or fall rate")
        axes[0][j].set_ylim(-0.05, 1.05)
        axes[1][j].set_ylabel("mean time to goal, completed [s]")
        for ax in axes[:, j]:
            ax.set_xlabel("planned clearance margin [m] (5 cm, 10, 20, robust 5 cm + tube)")
            ax.grid(alpha=0.3)
        axes[0][j].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(out / "margin_curve.png", dpi=150)
    plt.close(fig)


def table(rows, out):
    fmt = lambda v, d=2: "n/a" if v is None else (f"{v:.{d}f}" if isinstance(v, float) else str(v))  # noqa: E731
    lines = ["# Overnight speed sweep", "",
             "Cross-track: distance to the planned path (can reach an obstacle). Lag: the rest of the distance to the "
             "reference point at the same time (costs time, not clearance). Clipped: share of feedback updates whose "
             "velocity command hit its limit. Outside model: runs whose disturbances exceed robust's bound in more than "
             "1 % of intervals or leave the tube (trackA.sim.analyze_task25). Robust's tube: "
             f"{ROBUST_TUBE:.3f} m.", "",
             "| course | ground | cap [m/s] | controller | runs | success / collision / fall / timeout / no plan / "
             "crashed | time [s] | speed [m/s] | cross-track max (mean of p95) [m] | lag max [m] | min clearance [m] | "
             "clipped | outside model |", "|" + "---|" * 13]
    groups = {}
    for r in rows:
        groups.setdefault((r["course"], r.get("variant") or "-", r.get("v_cap"), r["controller"]), []).append(r)
    order = {c: i for i, c in enumerate(CTRL_ORDER)}
    for (course, variant, cap, ctrl), rs in sorted(
            groups.items(), key=lambda kv: ("flat" in kv[0][0], kv[0][1], kv[0][2] or 0, order.get(kv[0][3], 99))):
        counts = " / ".join(str(sum(r["outcome"] == o for r in rs)) for o, _ in OUTCOMES)
        ok = [r for r in rs if r["outcome"] == "success"]
        cts = [_num(r.get("cross_track_max")) for r in rs if _num(r.get("cross_track_max")) is not None]
        lags = [_num(r.get("lag_max")) for r in rs if _num(r.get("lag_max")) is not None]
        clr = [_num(r.get("body_clearance")) for r in rs if _num(r.get("body_clearance")) is not None]
        lines.append(
            f"| {course} | {variant} | {fmt(cap)} | {ctrl} | {len(rs)} | {counts} | "
            f"{fmt(mean([r.get('time_to_goal') for r in ok]), 1)} | {fmt(mean([r.get('achieved_speed_mean') for r in rs]))} | "
            f"{fmt(max(cts) if cts else None, 3)} ({fmt(mean([r.get('cross_track_p95') for r in rs]), 3)}) | "
            f"{fmt(max(lags) if lags else None, 3)} | {fmt(min(clr) if clr else None, 3)} | "
            f"{fmt(mean([r.get('cmd_saturated_fraction') for r in rs]))} | "
            f"{sum(r.get('model_label') == 'outside' for r in rs)} |")
    (out / "sweep_report.md").write_text("\n".join(lines) + "\n")
    with open(out / "sweep_runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=KEYS, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)


def report(run_dirs, out: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out.mkdir(parents=True, exist_ok=True)
    rows = load(run_dirs)
    table(rows, out)
    scatter_vs_speed(rows, "cross_track_max", "worst cross-track drift [m]", "drift_vs_speed.png", out, plt,
                     lines=((ROBUST_TUBE, "robust tube", "--"), (0.05, "5 cm margin", ":"),
                            (0.10, "10 cm", ":"), (0.20, "20 cm", ":")))
    scatter_vs_speed(rows, "lag_max", "worst along-track lag [m]", "lag_vs_speed.png", out, plt)
    outcomes_vs_speed(rows, out, plt)
    clip_rows = [dict(r, cmd_saturated_fraction=r.get("cmd_saturated_fraction"),
                      outcome="success" if r.get("model_label") != "outside" else "outside") for r in rows]
    scatter_vs_speed(clip_rows, "cmd_saturated_fraction", "clipped commands (x: outside model)",
                     "clipping_vs_speed.png", out, plt)
    margin_curve(rows, out, plt)
    print((out / "sweep_report.md").read_text())
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dirs", nargs="+", help="trackC.batch run folders (each has manifest.json and results/)")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    report(a.run_dirs, Path(a.out))


if __name__ == "__main__":
    main()
