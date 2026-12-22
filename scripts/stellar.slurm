#!/bin/bash
# mu x seed grid as in sweep.sh, runs packed onto whole nodes (pu-short allows 12 submitted / 8 running jobs per user)
# upload from the local repo first:
#   rsync -a --relative CMakeLists.txt external include src shaders scripts ~/stellar-remote/physicSim/repo/
#   cp ../scripts/stellar.slurm ~/stellar-remote/physicSim/scripts/
#   git rev-parse HEAD > ~/stellar-remote/physicSim/repo/commit.txt; git diff HEAD > ~/stellar-remote/physicSim/repo/uncommitted.patch
# then on the stellar login node, from ~/physicSim (compute nodes have no cmake or headers, so this builds once and submits itself):
#   bash scripts/stellar.slurm                                                                  full mu sweep
#   MUS="0.01 0.316 10" SEEDS="1 2 3" N_BODIES=400000 SWEEP_NAME=conv_N400000 CPUS=16 bash scripts/stellar.slurm
#   PARAMS="THICK_DISK=true HALO_V=0.7" sets any run parameter in consts.h at startup, give it its own SWEEP_NAME
#   EXTRAS="INFLOW_RATE=0.01,INFLOW_R_IN=6 INFLOW_RATE=0.02" crosses the grid with these parameter sets, each in its own subfolder
#SBATCH --job-name=physicSim
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --cpus-per-task=96
#SBATCH --constraint=cascade
#SBATCH --mem-per-cpu=2G
#SBATCH --output=/home/%u/physicSim/logs/%x-%A_%a.out
#SBATCH --mail-type=fail
#SBATCH --export=ALL

set -e
module purge
module load gsl/2.6

# lists kept separate from the exported strings, bash arrays don't reach the job
MU_LIST=(${MUS:-0.01 0.0178 0.0316 0.0562 0.1 0.178 0.316 0.562 1 1.78 3.16 5.62 10})
SEED_LIST=(${SEEDS:-1 2 3 4 5})
EXTRA_LIST=(${EXTRAS:-.})
N_BODIES=${N_BODIES:-100000}
GAS_MASS=1.5
STEPS=${STEPS:-2400}
CPUS=${CPUS:-8}
PER_NODE=$((96 / CPUS))
REPO=${REPO:-$HOME/physicSim/repo}
OUT=$HOME/physicSim/runs/${SWEEP_NAME:-mu}
PMASS=$(awk "BEGIN{printf \"%.6g\", $GAS_MASS / $N_BODIES}")
NRUNS=$((${#MU_LIST[@]} * ${#SEED_LIST[@]} * ${#EXTRA_LIST[@]}))
export MUS="${MU_LIST[*]}" SEEDS="${SEED_LIST[*]}" EXTRAS="${EXTRA_LIST[*]}" N_BODIES STEPS CPUS SWEEP_NAME PARAMS

# login node: build once, run parameters are set at startup, then submit one node per PER_NODE runs
if [ -z "$SLURM_ARRAY_TASK_ID" ]; then
    module load gcc-toolset/13
    mkdir -p "$OUT/bin" "$OUT/output" "$HOME/physicSim/logs"
    cp "$REPO/commit.txt" "$REPO/uncommitted.patch" "$OUT/" 2>/dev/null || true
    BUILD=$OUT/src
    rm -rf "$BUILD"; mkdir -p "$BUILD"
    cp -r "$REPO"/CMakeLists.txt "$REPO"/external "$REPO"/include "$REPO"/src "$REPO"/shaders "$BUILD/"
    cmake -S "$BUILD" -B "$BUILD/build" -DCMAKE_BUILD_TYPE=Release > /dev/null
    cmake --build "$BUILD/build" -j 8 > /dev/null
    cp "$BUILD/build/runSim" "$OUT/bin/runSim"
    rm -rf "$BUILD"
    sbatch --array=0-$(((NRUNS + PER_NODE - 1) / PER_NODE - 1)) --time=${TIME:-12:00:00} "$0"
    exit 0
fi

# compute node: PER_NODE runs side by side, each pinned to its own CPUS cores
run() {
    local k=$1 slot=$2
    local per=$((${#MU_LIST[@]} * ${#SEED_LIST[@]}))
    local x=${EXTRA_LIST[$((k / per))]} out=$OUT extra=""
    k=$((k % per))
    [ "$x" != . ] && out=$OUT/$(echo "$x" | tr ',=' '_-') && extra=${x//,/ }
    local mu=${MU_LIST[$((k / ${#SEED_LIST[@]}))]} seed=${SEED_LIST[$((k % ${#SEED_LIST[@]}))]}
    local mass=$(awk "BEGIN{printf \"%.6g\", $mu * $GAS_MASS}")
    local work=$out/work/M${mass}_s${seed}
    rm -rf "$work"; mkdir -p "$work/output" "$out/output"
    cd "$work"
    echo "start mu=$mu M=$mass seed=$seed N=$N_BODIES cores $((slot * CPUS))-$((slot * CPUS + CPUS - 1))"
    local args="N=$N_BODIES mass=$PMASS centMass=$mass SEED=$seed runSteps=$STEPS LOG_ENERGY=true $PARAMS $extra"
    echo "$args" > "$out/params_M${mass}_s${seed}.txt"
    OMP_NUM_THREADS=$CPUS taskset -c $((slot * CPUS))-$((slot * CPUS + CPUS - 1)) /usr/bin/time -f "M=$mass s=$seed wall %e s" "$OUT/bin/runSim" --headless $args > run.log
    cp -r output/. "$out/output/"
    # home quota is tight, keep only the outputs
    cd "$out" && rm -rf "$work"
    echo "Done mu=$mu M=$mass seed=$seed N=$N_BODIES"
}
echo "$(hostname) task $SLURM_ARRAY_TASK_ID, $PER_NODE runs of $CPUS threads"
for slot in $(seq 0 $((PER_NODE - 1))); do
    k=$((SLURM_ARRAY_TASK_ID * PER_NODE + slot))
    [ $k -lt $NRUNS ] && run $k $slot &
done
wait
