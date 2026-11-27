"""Before/after table for a friction-limit batch against the Nov 24-26 baseline, on the same seeds only.

    python trackA/results/friction_limits/compare_batches.py <new runs.csv> [<baseline runs.csv> ...]   (from the repo root)
Prints a markdown table per (course, version, push): goals, falls, runs with contact, worst and median error.
"""
import csv
import statistics
import sys
from collections import defaultdict

new_path, base_paths = sys.argv[1], sys.argv[2:] or [
    "trackA/results/mid_layer_j9_friction/runs.csv", "trackA/results/mid_layer_j9_friction_fresh/runs.csv"]
new = {r["name"]: r for r in csv.DictReader(open(new_path))}
base = {}
for p in base_paths:
    for r in csv.DictReader(open(p)):
        base.setdefault(r["name"], r)          # first file wins (original seeds before fresh ones)


def stats(rows):
    goals = sum(r["outcome"] == "goal" for r in rows)
    falls = sum(r["outcome"] == "terminated" for r in rows)
    contact = sum(int(r["wall_contact_steps"] or 0) > 0 for r in rows)
    err = [100 * float(r["max_ref_error"]) for r in rows if r.get("max_ref_error")]
    out = sum(float(r["max_ref_over_tube"]) > 1.0 for r in rows if r.get("max_ref_over_tube"))
    times = [float(r["time"]) for r in rows if r["outcome"] == "goal" and r.get("time")]
    return dict(n=len(rows), goals=goals, falls=falls, contact=contact, out=out,
                worst=max(err) if err else None, median=statistics.median(err) if err else None,
                time=statistics.mean(times) if times else None)


def pair(a, b, key, digits=None):
    va, vb = a[key], b[key]
    show = (lambda v: "n/a" if v is None else (f"{v:.{digits}f}" if digits is not None else str(v)))
    return f"{show(va)} → {show(vb)}"


groups = defaultdict(list)
for name, r in new.items():
    if name in base:
        groups[(r["course_name"], r["version"], float(r["push_accel"]))].append(name)
missing = sorted(n for n in new if n not in base)
print("| course | version | push [m/s²] | seeds | goals | falls | runs with contact | runs outside tube | "
      "worst error [cm] | median worst error [cm] | mean time to goal [s] |")
print("|---|---|---|---|---|---|---|---|---|---|---|")
order = {"follower": 0, "lqr": 1, "QP carried": 2, "QP measured": 3}
for key in sorted(groups, key=lambda k: (k[0] != "midlayer_test_v1", k[2], order.get(k[1], 9))):
    names = sorted(groups[key])
    seeds = ",".join(str(int(new[n]["seed"])) for n in names)
    a, b = stats([base[n] for n in names]), stats([new[n] for n in names])
    goals = f"{a['goals']}/{a['n']} → {b['goals']}/{b['n']}"
    print(f"| {key[0]} | {key[1]} | {key[2]:g} | {seeds} | {goals} | {pair(a, b, 'falls')} | {pair(a, b, 'contact')} | "
          f"{pair(a, b, 'out')} | {pair(a, b, 'worst', 1)} | {pair(a, b, 'median', 1)} | {pair(a, b, 'time', 1)} |")
if missing:
    print(f"\nNo baseline for: {', '.join(missing)}")
