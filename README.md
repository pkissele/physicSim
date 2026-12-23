# physicSim

Simulation of Feedback Mechanisms Arising From Diversely Seeded Star and Black Hole Formation

<br>

**Branches:**
- Main (SPH, most updated)
- Parallel (Gravity, Parallelized tree)
- Tree (Gravity, Basic quadtree)
- Standard (Gravity, Pairwise exact computation)

<br>

**Build & Run Instructions (linux only)**
1. Clone the git repo
2. Make sure to install the correct packages for:
    - Eigen
    - GSL
    - OpenGL
    - GLFW
    - OpenMP
    - PNG
3. Create a 'build/' directory in project root
4. Run 'cmake -B build' to initialize cmake
5. Run 'cmake --build build' to compile the project
6. Run './build/runSim' to execute the file
7. Only step 6 is needed to run and only step 5 is needed if changes are made

<br>

**Running**
- `./build/runSim --headless NAME=value ...` sets run parameters (registered in `setParams` in `src/utils.cpp`), e.g. `./build/runSim --headless centMass=15 THICK_DISK=true`
- Star formation logs, diagnostics and snapshots are written to `output/`

<br>

**Scripts**
- `sweep.sh`, `stellar.slurm`: parameter sweeps, locally and on a Slurm cluster
- `benchmark.sh`, `bench.slurm`: timing benchmarks
- `toomre.py`, `inflowQ.py`, `inflowFit.py`: Toomre and inflow analysis
- `makeFigures.py`: figures for the paper
