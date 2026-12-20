#!/bin/bash
set -e

MASSES=(1 5 10 15 20 25 30 35 40 45 50 55 60 65 70 75 80)

cmake --build build
for mass in "${MASSES[@]}"; do
    echo "=== Running with centMass = $mass ==="

    # Run headlessly or normally — add --save or other flags as needed
    ./build/runSim --headless centMass=$mass

    echo "Done with centMass = $mass"
done

echo "All runs complete."
