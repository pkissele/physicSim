#!/bin/bash
# timing benchmarks for the appendix on one whole node, serial build plus thread scaling
# on the stellar login node, from ~/physicSim: bash scripts/bench.slurm (builds, then submits itself)
#SBATCH --job-name=physicBench
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --cpus-per-task=96
#SBATCH --constraint=cascade
#SBATCH --exclusive
#SBATCH --mem-per-cpu=2G
#SBATCH --time=23:00:00
#SBATCH --output=/home/%u/physicSim/logs/%x-%j.out
#SBATCH --export=ALL

set -e
module purge
module load gsl/2.6
REPO=${REPO:-$HOME/physicSim/repo}
OUT=$HOME/physicSim/runs/bench

# login node: build the threaded and serial binaries once, then submit
if [ -z "$SLURM_JOB_ID" ]; then
    module load gcc-toolset/13
    mkdir -p "$OUT/bin" "$HOME/physicSim/logs"
    for kind in threaded serial; do
        BUILD=$OUT/src_$kind
        rm -rf "$BUILD"; mkdir -p "$BUILD"
        cp -r "$REPO"/CMakeLists.txt "$REPO"/external "$REPO"/include "$REPO"/src "$REPO"/shaders "$BUILD/"
        [ $kind = serial ] && sed -i 's/^find_package(OpenMP REQUIRED)//; s/OpenMP::OpenMP_CXX/pthread/; s/ -fopenmp//' "$BUILD/CMakeLists.txt"
        cmake -S "$BUILD" -B "$BUILD/build" -DCMAKE_BUILD_TYPE=Release > /dev/null
        cmake --build "$BUILD/build" -j 8 > /dev/null
        cp "$BUILD/build/runSim" "$OUT/bin/runSim_$kind"
        rm -rf "$BUILD"
    done
    cp "$REPO/scripts/benchmark.sh" "$OUT/bin/"
    sbatch "$0"
    exit 0
fi

# compute node: one benchmark at a time so runs never share cores
cd "$OUT"
BIN=$OUT/bin/runSim_serial OUT=$OUT/serial taskset -c 0 bash bin/benchmark.sh
BIN=$OUT/bin/runSim_threaded OUT=$OUT/n16 THREADS=16 taskset -c 0-15 bash bin/benchmark.sh
BIN=$OUT/bin/runSim_threaded OUT=$OUT/threads NS="10000 100000 1000000" THREADS="1 2 4 8 16 32 48" SEEDS="1 2" taskset -c 0-47 bash bin/benchmark.sh
