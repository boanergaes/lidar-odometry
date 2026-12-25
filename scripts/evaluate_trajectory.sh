#!/usr/bin/env bash
set -euo pipefail

# Export trajectories and evaluate ATE/RPE for a specific run_id under results/runs/<run_id>/.
# Usage: ./scripts/evaluate_trajectory.sh --run-id <run_id>

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUN_ID=""

while [[ $# -gt 0 ]]; do
    case "$1" in
        --run-id) RUN_ID="$2"; shift 2 ;;
        *) echo "Unknown arg: $1"; exit 1 ;;
    esac
done

if [ -z "${RUN_ID}" ]; then
    echo "Usage: $0 --run-id <run_id>"
    exit 1
fi

RUN_DIR="${ROOT_DIR}/results/runs/${RUN_ID}"
BAG_CONT="/ws/results/runs/${RUN_ID}/bag"
TRAJ_DIR_CONT="/ws/results/runs/${RUN_ID}/trajectories"
METRICS_DIR_CONT="/ws/results/runs/${RUN_ID}/metrics"
PLOTS_DIR_CONT="/ws/results/runs/${RUN_ID}/plots"
EST_TUM="${TRAJ_DIR_CONT}/est_${RUN_ID}.txt"
GT_TUM="${TRAJ_DIR_CONT}/gt_${RUN_ID}.txt"

mkdir -p "${RUN_DIR}/trajectories" "${RUN_DIR}/metrics" "${RUN_DIR}/plots"

podman run --rm --security-opt label=disable \
    -v "${ROOT_DIR}:/ws" -w /ws genz-icp-ros2:humble \
    bash -c "
        set -eo pipefail
        export MPLBACKEND=Agg

        echo '=== Exporting trajectories for ${RUN_ID} ==='
        python3 /ws/scripts/export_trajectory.py \
            --bag ${BAG_CONT} \
            --gt-poses /ws/datasets/kitti_04/gt/dataset/poses/04.txt \
            --timestamps /ws/datasets/kitti_04/2011_09_30/2011_09_30_drive_0016_sync/velodyne_points/timestamps.txt \
            --calib /ws/datasets/kitti_04/2011_09_30/calib_velo_to_cam.txt \
            --out-est ${EST_TUM} \
            --out-gt ${GT_TUM}

        echo '=== Running evo_ape (SE(3) aligned) ==='
        evo_ape tum ${GT_TUM} ${EST_TUM} -a \
            --save_results ${METRICS_DIR_CONT}/ape_${RUN_ID}.zip

        echo '=== Running evo_rpe (10m distance interval) ==='
        evo_rpe tum ${GT_TUM} ${EST_TUM} -a --delta 10 --delta_unit m \
            --save_results ${METRICS_DIR_CONT}/rpe_10m_${RUN_ID}.zip

        echo '=== Running evo_rpe (10 frames ~1.0s interval) ==='
        evo_rpe tum ${GT_TUM} ${EST_TUM} -a --delta 10 --delta_unit f \
            --save_results ${METRICS_DIR_CONT}/rpe_10f_${RUN_ID}.zip

        python3 /ws/scripts/generate_plots.py --run-id ${RUN_ID}
    "

echo "Evaluation complete for ${RUN_ID}."
echo "  Metrics: ${RUN_DIR}/metrics/summary.csv"
echo "  Plots:   ${RUN_DIR}/plots/"
