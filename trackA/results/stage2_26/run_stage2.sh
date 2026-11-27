#!/usr/bin/env bash
# Stage 2 end to end (task 2.6): measured-state mid layer on mixed_v1, no pushes, sampled starts.
# Usage: bash trackA/results/stage2_26/run_stage2.sh <code dir (fixed copy)> <repo dir> <gap> <seeds...>
# Runs both patch variants for each seed, 6 at a time; logs to <repo>/data/stage2_26/<timestamp>/.
CODE=$1; REPO=$2; GAP=$3; shift 3; SEEDS="$*"
OUT=$REPO/data/stage2_26/$(date +%Y%m%d_%H%M%S)
mkdir -p "$OUT"
cd "$REPO/Quadruped-PyMPC" && eval "$(pixi shell-hook -e humble-no-cuda)" 2>/dev/null   # pixi's hook reads unset variables,
set -u                                                                                  # so set -u only after it
cd "$CODE" && export PYTHONPATH=$CODE:$REPO/Quadruped-PyMPC
echo "python $(which python)"
echo "code $(git -C "$CODE" rev-parse --short HEAD) | gap $GAP | seeds $SEEDS | out $OUT"
jobs=()
for s in $SEEDS; do for v in low high; do jobs+=("$s $v"); done; done
printf '%s\n' "${jobs[@]}" | xargs -P 6 -L 1 bash -c '
  s=$0; v=$1; tag=mixed_g'"$GAP"'_${v}_s$(printf %02d $s)
  python -m trackA.sim.run_midlayer --course trackC/courses/mixed_v1.yaml --gap '"$GAP"' --variant $v --seed $s \
    --sampled-start --controller tube --no-render --timeout 150 --log-dir '"$OUT"' --tag $tag \
    --json '"$OUT"'/$tag.json --solver-dir '"$OUT"'/solvers/$tag --plan-cache '"$OUT"'/plans > '"$OUT"'/$tag.log 2>&1
  echo "$tag: exit $?"'
echo "done: $OUT"
