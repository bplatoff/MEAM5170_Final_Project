#!/usr/bin/env bash
# Reproduce the 0.70 m low-friction mixed-ramp stress test.
# Run from MEAM5170_Final_Project root, in the existing humble-no-cuda Pixi environment.
# Tested against Ben's overnight-sweep branch at 94b385d.
# Does not alter source files, check out branches, commit, push, or install dependencies.
set -euo pipefail

if [[ ! -f trackC/batch.py || ! -f trackC/courses/mixed_v1.yaml ]]; then
    echo "Run this script from the MEAM5170_Final_Project repository root." >&2
    exit 1
fi

python - <<'PY'
import casadi, mujoco, gym_quadruped, acados_template
from trackC.batch import CONTROLLERS, parse_v_caps
for name in ('nominal_mpc', 'margin10', 'margin20', 'robust'):
    assert name in CONTROLLERS, f"Missing {name}: use Ben's overnight-sweep branch."
assert parse_v_caps("0.30") == [0.30]
print("Project environment and overnight batch interface verified.")
PY

if [[ -n "${ACADOS_SOURCE_DIR:-}" && ! -f "$ACADOS_SOURCE_DIR/lib/link_libs.json" ]]; then
    echo "ACADOS_SOURCE_DIR points to an invalid acados installation: $ACADOS_SOURCE_DIR" >&2
    echo 'If your existing Pixi prefix holds lib/link_libs.json, run export ACADOS_SOURCE_DIR="$CONDA_PREFIX" and retry.' >&2
    exit 1
fi

GAP="${GAP:-0.70}"
V_CAP="${V_CAP:-0.30}"
WORKERS="${WORKERS:-2}"
WALL_TIMEOUT="${WALL_TIMEOUT:-1800}"
OUT="${OUT:-data/narrow_gap_reproduction}"
read -r -a SEEDS <<< "${SEED_LIST:-0}"
export PYTHONUNBUFFERED=1
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export MKL_NUM_THREADS="${MKL_NUM_THREADS:-1}"

echo "Git revision: $(git rev-parse --short HEAD)"
echo "Stress test: gap=$GAP m, cap=$V_CAP m/s, seeds=${SEEDS[*]}"
python -m trackC.batch \
    --course trackC/courses/mixed_v1.yaml \
    --gaps "$GAP" --variants low \
    --seed-list "${SEEDS[@]}" \
    --controllers nominal_mpc margin10 margin20 robust \
    --v-caps "$V_CAP" --time-weight 1.0 \
    --timeout 120 --wall-timeout "$WALL_TIMEOUT" \
    --workers "$WORKERS" --out "$OUT/stress"

# Optional control: lower the speed without changing geometry or the start seeds.
# A successful collision-free run is a witness that the narrower course can be traversed.
if [[ "${BASELINE:-0}" == 1 ]]; then
    python -m trackC.batch \
        --course trackC/courses/mixed_v1.yaml \
        --gaps "$GAP" --variants low \
        --seed-list "${SEEDS[@]}" \
        --controllers nominal_mpc \
        --v-caps 0.18 --time-weight 1.0 \
        --timeout 120 --wall-timeout "$WALL_TIMEOUT" \
        --workers "$WORKERS" --out "$OUT/slow_control"
fi
echo "Results: $OUT"
