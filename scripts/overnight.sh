#!/usr/bin/env bash
# Overnight speed sweep (Dec 9 2026 plan): nominal vs nominal_mpc vs robust against the mid layer's speed cap, on
# mixed_v1 (ramp) and mixed_flat_v1, on low and matched ground; then the fixed-margin baselines on low ground.
#
#   scripts/overnight.sh                     start a new sweep in data/sweep/<timestamp>
#   scripts/overnight.sh data/sweep/<stamp>  resume one: finished runs are kept, the rest run (safe to repeat)
#   SMOKE=1 scripts/overnight.sh             a few minutes: 1 seed, 1 cap per course, 20 s runs, to check the setup
#
# Run it inside tmux so closing the terminal does not stop it:  tmux new -s sweep  then  scripts/overnight.sh
# (detach with Ctrl-b d, reattach with tmux attach -t sweep). It keeps the PC awake with systemd-inhibit.
# Do not pull, switch branch or edit the repo while it runs: every job starts a fresh Python process from this code.
#
# Two lanes run side by side with 2 workers each (4 simulations on the i7-6700K):
#   ramp lane  mixed_v1       caps 0.18 0.22 0.25 0.30   phase 1 (48 runs), then margins (16)
#   flat lane  mixed_flat_v1  caps 0.22 0.35 0.50 0.70   phase 1 (48 runs), then margins (16)
# phase 1: nominal (plan 0.5, feet 0.5, no tube), nominal_mpc (0.5 / 0.3, no tube), robust (0.5 / 0.3, tube);
#          ground low (0.3 patch at the gap) and matched (all 0.5); gap 1.5 m; seeds 0 and 1; time weight 1.0.
# margins: margin10 and margin20 (0.5 / 0.3, no tube, 10 / 20 cm footprint margin), low ground only.
# 128 runs, about 5.5 to 6 h. When both lanes finish it writes <sweep>/report (trackC.sweep_report) and <sweep>/DONE.
set -eo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)

if [ -z "${OVERNIGHT_INHIBITED:-}" ] && command -v systemd-inhibit >/dev/null \
   && systemd-inhibit --what=sleep:idle --who=meam5170 --why=test true 2>/dev/null; then
  export OVERNIGHT_INHIBITED=1
  exec systemd-inhibit --what=sleep:idle --who=meam5170 --why="MEAM 5170 overnight sweep" "$0" "$@"
fi
[ -n "${OVERNIGHT_INHIBITED:-}" ] || echo "warning: systemd-inhibit unavailable; disable suspend in Settings > Power"

cd "$REPO/Quadruped-PyMPC" && eval "$(pixi shell-hook -e humble-no-cuda)" 2>/dev/null  # the hook reads unset variables,
set -u                                                                                 # so set -u only after it
cd "$REPO"
export PYTHONPATH=$REPO:$REPO/Quadruped-PyMPC
export PYTHONUNBUFFERED=1
python -c "import casadi, mujoco, gym_quadruped, acados_template" || { echo "not in the pixi environment"; exit 1; }

if [ "${SMOKE:-0}" = 1 ]; then
  SWEEP=${1:-data/sweep_smoke/$(date +%Y%m%d_%H%M%S)}
  RAMP_CAPS=0.30; FLAT_CAPS=0.70; SEEDS=1; TIMEOUT=20; WALL=900
else
  SWEEP=${1:-data/sweep/$(date +%Y%m%d_%H%M%S)}
  RAMP_CAPS=0.18,0.22,0.25,0.30; FLAT_CAPS=0.22,0.35,0.50,0.70; SEEDS=2; TIMEOUT=150; WALL=3600
fi
mkdir -p "$SWEEP"
echo "sweep $SWEEP | commit $(git rev-parse --short HEAD)$(git diff --quiet || echo ' (uncommitted changes)') | python $(which python)"

latest() {   # newest run folder under $1 whose job files were all written, or nothing
  local d
  for d in $(ls -d "$1"/*/ 2>/dev/null | sort -r); do
    if [ -f "$d/manifest.json" ] && [ "$(ls "$d/jobs" 2>/dev/null | wc -l)" -eq \
         "$(python -c "import json,sys; print(json.load(open(sys.argv[1]))['jobs'])" "$d/manifest.json")" ]; then
      echo "${d%/}"; return
    fi
  done
}

run_batch() {   # run_batch <name> <batch args...>: resume the newest complete folder under $SWEEP/<name>, or start one
  local out=$SWEEP/$1; shift
  local existing; existing=$(latest "$out")
  if [ -n "$existing" ]; then
    echo "== resume $existing"
    python -m trackC.batch --resume "$existing" --workers 2 --wall-timeout "$WALL"
  else
    echo "== new batch in $out: $*"
    python -m trackC.batch "$@" --gaps 1.5 --seeds "$SEEDS" --time-weight 1.0 --timeout "$TIMEOUT" \
      --wall-timeout "$WALL" --workers 2 --out "$out"
  fi
}

lane() {   # lane <name> <course> <caps>
  local name=$1 course=$2 caps=$3 status=0
  run_batch "$name/phase1" --course "$course" --v-caps "$caps" --controllers nominal nominal_mpc robust \
    --variants low matched || status=$?
  run_batch "$name/margin" --course "$course" --v-caps "$caps" --controllers margin10 margin20 \
    --variants low || status=$?
  return $status
}

start=$(date +%s)
lane ramp trackC/courses/mixed_v1.yaml "$RAMP_CAPS" > "$SWEEP/ramp.log" 2>&1 & ramp_pid=$!
sleep 60      # let the first lane build its scenes and solvers before the second starts
lane flat trackC/courses/mixed_flat_v1.yaml "$FLAT_CAPS" > "$SWEEP/flat.log" 2>&1 & flat_pid=$!
echo "ramp lane pid $ramp_pid -> $SWEEP/ramp.log"
echo "flat lane pid $flat_pid -> $SWEEP/flat.log"
echo "follow with: tail -f $SWEEP/ramp.log   (results so far: ls $SWEEP/*/*/*/results | wc -l)"
ramp_status=0; flat_status=0
wait $ramp_pid || ramp_status=$?
wait $flat_pid || flat_status=$?

dirs=()
for n in ramp/phase1 ramp/margin flat/phase1 flat/margin; do
  d=$(latest "$SWEEP/$n"); [ -n "$d" ] && dirs+=("$d")
done
report_status=0
python -m trackC.sweep_report "${dirs[@]}" --out "$SWEEP/report" > "$SWEEP/report.log" 2>&1 || report_status=$?
outcomes() { for d in "${dirs[@]}"; do cat "$d"/results/*.json 2>/dev/null; done | grep -o '"outcome": "[a-z_]*"'; }
{
  echo "finished $(date)  after $(( ($(date +%s) - start) / 60 )) min"
  echo "ramp lane exit $ramp_status, flat lane exit $flat_status, report exit $report_status"
  echo "results written: $(outcomes | wc -l)"
  echo "outcomes:"; outcomes | sort | uniq -c
  echo "report: $SWEEP/report/sweep_report.md"
} | tee "$SWEEP/DONE"
