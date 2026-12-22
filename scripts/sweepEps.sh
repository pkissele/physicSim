#!/bin/bash
set -e

MASSES=(1 40 80)
SEEDS=(1 2)
EPSS=(0.5 0.1 0.02 0.01)
N_BODIES=100000
STEPS=$((1500 + 100))
OUT=runs/eps
mkdir -p "$OUT"

git rev-parse HEAD > "$OUT/commit.txt"
git diff HEAD > "$OUT/uncommitted.patch"
cmake --build build

for eps in "${EPSS[@]}"; do
    for mass in "${MASSES[@]}"; do
        for seed in "${SEEDS[@]}"; do
            args="centMass=$mass SEED=$seed runSteps=$STEPS N=$N_BODIES gravEpsilon=$eps LOG_ENERGY=true"
            echo "$args" > "$OUT/params_M${mass}_s${seed}_e${eps}.txt"
            ./build/runSim --headless $args > /dev/null

            echo "Done M=$mass seed=$seed eps=$eps"
        done
    done
done

echo "All runs complete."
