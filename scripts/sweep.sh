#!/bin/bash
set -e
 
CONSTS_FILE="include/consts.h"
MASSES=(1 5 10 15 20 25 30 35 40 45 50 55 60 65 70 75 80)
SEEDS=(1 2 3 4 5)
N_BODIES=100000
EPS=0.5
STEPS=$((1500 + 100))
OUT=runs/${SWEEP_NAME:-sweep}
mkdir -p "$OUT/output"

git rev-parse HEAD > "$OUT/commit.txt"
git diff HEAD > "$OUT/uncommitted.patch"
cp "$CONSTS_FILE" "$OUT/consts.h.bak"
trap 'cp "$OUT/consts.h.bak" "$CONSTS_FILE"' EXIT

for mass in "${MASSES[@]}"; do
    for seed in "${SEEDS[@]}"; do
        sed -i "s/constexpr double centMass = [0-9.]*/constexpr double centMass = $mass/" "$CONSTS_FILE"
        sed -i "s/constexpr int SEED = [-0-9.]*/constexpr int SEED = $seed/" "$CONSTS_FILE"
        sed -i "s/constexpr int runSteps = [0-9.]*/constexpr int runSteps = $STEPS/" "$CONSTS_FILE"
        sed -i "s/constexpr int N = [0-9]*/constexpr int N = $N_BODIES/" "$CONSTS_FILE"
        sed -i "s/constexpr float gravEpsilon = [0-9.]*/constexpr float gravEpsilon = $EPS/" "$CONSTS_FILE"
        sed -i "s/constexpr bool LOG_ENERGY = [a-z]*/constexpr bool LOG_ENERGY = true/" "$CONSTS_FILE"
        cp "$CONSTS_FILE" "$OUT/consts_M${mass}_s${seed}_e${EPS}.h"
        cmake --build build
 
        # outputs land in $OUT/output
        (cd "$OUT" && ../../build/runSim --headless > /dev/null)
 
        echo "Done M=$mass seed=$seed"
    done
done
 
echo "All runs complete."
