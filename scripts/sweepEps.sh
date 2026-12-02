#!/bin/bash
set -e

CONSTS_FILE="include/consts.h"
MASSES=(1 40 80)
SEEDS=(1 2)
EPSS=(0.5 0.1 0.02 0.01)
N_BODIES=100000
STEPS=$((1500 + 100))
OUT=runs/eps
mkdir -p "$OUT"

git rev-parse HEAD > "$OUT/commit.txt"
git diff HEAD > "$OUT/uncommitted.patch"
cp "$CONSTS_FILE" "$OUT/consts.h.bak"

for eps in "${EPSS[@]}"; do
    for mass in "${MASSES[@]}"; do
        for seed in "${SEEDS[@]}"; do
            sed -i "s/constexpr double centMass = [0-9.]*/constexpr double centMass = $mass/" "$CONSTS_FILE"
            sed -i "s/constexpr int SEED = [-0-9.]*/constexpr int SEED = $seed/" "$CONSTS_FILE"
            sed -i "s/constexpr int runSteps = [0-9.]*/constexpr int runSteps = $STEPS/" "$CONSTS_FILE"
            sed -i "s/constexpr int N = [0-9]*/constexpr int N = $N_BODIES/" "$CONSTS_FILE"
            sed -i "s/constexpr float gravEpsilon = [0-9.]*/constexpr float gravEpsilon = $eps/" "$CONSTS_FILE"
            sed -i "s/constexpr bool LOG_ENERGY = [a-z]*/constexpr bool LOG_ENERGY = true/" "$CONSTS_FILE"
            cp "$CONSTS_FILE" "$OUT/consts_M${mass}_s${seed}_e${eps}.h"
            cmake --build build

            ./build/runSim --headless > /dev/null

            echo "Done M=$mass seed=$seed eps=$eps"
        done
    done
done

mv "$OUT/consts.h.bak" "$CONSTS_FILE"
echo "All runs complete."
