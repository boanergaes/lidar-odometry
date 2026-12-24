#!/usr/bin/env bash
set -euo pipefail

# Evaluate estimated trajectory against ground truth using evo (ATE and RPE)
# and generate summary metrics + plots.

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
GT_TUM="/ws/results/trajectories/kitti_04_gt.txt"
EST_TUM="/ws/results/trajectories/genz_icp_kitti_04.txt"

mkdir -p "${ROOT_DIR}/results/metrics" "${ROOT_DIR}/results/plots"

podman run --rm --security-opt label=disable \
    -v "${ROOT_DIR}:/ws" -w /ws genz-icp-ros2:humble \
    bash -c "
        set -eo pipefail
        export MPLBACKEND=Agg

        echo '=== Running evo_ape (SE(3) aligned) ==='
        evo_ape tum ${GT_TUM} ${EST_TUM} -a \
            --save_results /ws/results/metrics/ape_kitti_04.zip

        echo '=== Running evo_rpe (10m distance interval) ==='
        evo_rpe tum ${GT_TUM} ${EST_TUM} -a --delta 10 --delta_unit m \
            --save_results /ws/results/metrics/rpe_10m_kitti_04.zip

        echo '=== Running evo_rpe (10 frames ~1.0s interval) ==='
        evo_rpe tum ${GT_TUM} ${EST_TUM} -a --delta 10 --delta_unit f \
            --save_results /ws/results/metrics/rpe_10f_kitti_04.zip

        python3 /ws/scripts/generate_plots.py
    "

echo "Evaluation complete. Metrics in results/metrics/, plots in results/plots/"
