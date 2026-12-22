#!/bin/bash
set -e

# wall time per step, from the difference of two run lengths so startup and relaxation drop out
BIN=$(realpath ${BIN:-build/runSim})
NS=(${NS:-10000 20000 50000 100000 200000 500000 1000000})
THREADS=(${THREADS:-1})
SEEDS=(${SEEDS:-1 2 3})
GAS_MASS=1.5
STEPS_A=${STEPS_A:-50}
STEPS_B=${STEPS_B:-150}
OUT=${OUT:-runs/bench}
mkdir -p "$OUT"
cd "$OUT"

wall() {
    /usr/bin/time -f %e "$BIN" --headless N=$1 mass=$2 centMass=20 SEED=$3 runSteps=$4 2>&1 > /dev/null | tail -1
}

for n in "${NS[@]}"; do
    pmass=$(awk "BEGIN{printf \"%.6g\", $GAS_MASS / $n}")
    for threads in "${THREADS[@]}"; do
        export OMP_NUM_THREADS=$threads
        for seed in "${SEEDS[@]}"; do
            a=$(wall $n $pmass $seed $STEPS_A)
            b=$(wall $n $pmass $seed $STEPS_B)
            echo "$n $threads $seed $(awk "BEGIN{print ($b - $a) / ($STEPS_B - $STEPS_A)}")" | tee -a bench.txt
        done
    done
done
