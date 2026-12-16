#!/bin/bash
set -e

CONSTS_FILE="include/consts.h"
# mu = M_BH / M_gas, log spaced over 0.01-10
MUS=(${MUS:-0.01 0.0178 0.0316 0.0562 0.1 0.178 0.316 0.562 1 1.78 3.16 5.62 10})
SEEDS=(${SEEDS:-1 2 3 4 5})
N_BODIES=${N_BODIES:-100000}
# total gas mass fixed, particle mass scales as 1/N
GAS_MASS=1.5
EPS=0.5
STEPS=${STEPS:-2400}
OUT=runs/${SWEEP_NAME:-mu}
mkdir -p "$OUT/output"

git rev-parse HEAD > "$OUT/commit.txt"
git diff HEAD > "$OUT/uncommitted.patch"
cp "$CONSTS_FILE" "$OUT/consts.h.bak"
trap 'cp "$OUT/consts.h.bak" "$CONSTS_FILE"' EXIT

PMASS=$(awk "BEGIN{printf \"%.6g\", $GAS_MASS / $N_BODIES}")
for mu in "${MUS[@]}"; do
    mass=$(awk "BEGIN{printf \"%.6g\", $mu * $GAS_MASS}")
    for seed in "${SEEDS[@]}"; do
        sed -i "s/constexpr double centMass = [0-9.e-]*/constexpr double centMass = $mass/" "$CONSTS_FILE"
        sed -i "s/constexpr double mass = [0-9.e-]*/constexpr double mass = $PMASS/" "$CONSTS_FILE"
        sed -i "s/constexpr int SEED = [-0-9.]*/constexpr int SEED = $seed/" "$CONSTS_FILE"
        sed -i "s/constexpr int runSteps = [0-9.]*/constexpr int runSteps = $STEPS/" "$CONSTS_FILE"
        sed -i "s/constexpr int N = [0-9]*/constexpr int N = $N_BODIES/" "$CONSTS_FILE"
        sed -i "s/constexpr float gravEpsilon = [0-9.]*/constexpr float gravEpsilon = $EPS/" "$CONSTS_FILE"
        sed -i "s/constexpr bool LOG_ENERGY = [a-z]*/constexpr bool LOG_ENERGY = true/" "$CONSTS_FILE"
        cp "$CONSTS_FILE" "$OUT/consts_M${mass}_s${seed}_e${EPS}.h"
        cmake --build build

        # outputs land in $OUT/output
        (cd "$OUT" && ../../build/runSim --headless > /dev/null)

        echo "Done mu=$mu M=$mass seed=$seed"
    done
done

echo "All runs complete."
