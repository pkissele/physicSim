#!/bin/bash
set -e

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
cmake --build build

PMASS=$(awk "BEGIN{printf \"%.6g\", $GAS_MASS / $N_BODIES}")
for mu in "${MUS[@]}"; do
    mass=$(awk "BEGIN{printf \"%.6g\", $mu * $GAS_MASS}")
    for seed in "${SEEDS[@]}"; do
        # PARAMS="THICK_DISK=true" adds any other run parameter
        args="N=$N_BODIES mass=$PMASS centMass=$mass SEED=$seed runSteps=$STEPS gravEpsilon=$EPS LOG_ENERGY=true $PARAMS"
        echo "$args" > "$OUT/params_M${mass}_s${seed}_e${EPS}.txt"

        # outputs land in $OUT/output
        (cd "$OUT" && ../../build/runSim --headless $args > /dev/null)

        echo "Done mu=$mu M=$mass seed=$seed"
    done
done

echo "All runs complete."
