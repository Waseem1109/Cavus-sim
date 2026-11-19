#!/bin/bash
# Builds the optional CUDA stitching library (needs the CUDA toolkit: nvcc).  Run from the package folder.
set -e
cd "$(dirname "$0")/.."
nvcc -O3 -shared -Xcompiler -fPIC src/cuda/remap.cu -o cavus_sim/libcavus_cuda.so
echo "built cavus_sim/libcavus_cuda.so  (rebuild the package afterwards: colcon build --packages-select cavus_sim --symlink-install)"
