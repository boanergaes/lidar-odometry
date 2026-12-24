#!/usr/bin/env bash
set -euo pipefail

# Run GenZ-ICP on KITTI Seq. 04 inside the ROS 2 Humble Podman container,
# record /genz/odometry and /genz/trajectory, and optionally launch RViz2.
# Usage: ./scripts/run_odometry.sh [--no-viz] [--rate 1.0]

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAG_DIR="${ROOT_DIR}/datasets/kitti_04/kitti_04_bag"
OUT_BAG="${ROOT_DIR}/results/bags/kitti_04_run"
LOG_DIR="${ROOT_DIR}/results/logs"
VISUALIZE="true"
RATE="0.2"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --no-viz) VISUALIZE="false"; shift ;;
        --rate) RATE="$2"; shift 2 ;;
        *) echo "Unknown arg: $1"; exit 1 ;;
    esac
done

mkdir -p "${ROOT_DIR}/results/bags" "${LOG_DIR}"
rm -rf "${OUT_BAG}"

if [ ! -d "${BAG_DIR}" ]; then
    echo "Error: ROS 2 bag not found at ${BAG_DIR}. Run scripts/kitti_to_ros2bag.py first."
    exit 1
fi

GUI_ARGS=()
if [ "${VISUALIZE}" = "true" ]; then
    xhost +local: 2>/dev/null || true
    GUI_ARGS=(-e "DISPLAY=${DISPLAY:-:0}" -v /tmp/.X11-unix:/tmp/.X11-unix:rw --device /dev/dri)
fi

podman run --rm --security-opt label=disable \
    "${GUI_ARGS[@]}" \
    -v "${ROOT_DIR}:/ws" -w /ws genz-icp-ros2:humble \
    bash -c "
        set -eo pipefail
        source /opt/ros/humble/setup.bash
        source /ws/install/setup.bash

        ros2 launch genz_icp odometry.launch.py \
            topic:=/velodyne_points \
            config_file:=kitti.yaml \
            visualize:=${VISUALIZE} \
            > /ws/results/logs/genz_icp_node.log 2>&1 &
        LAUNCH_PID=\$!

        sleep 3

        ros2 bag record -o /ws/results/bags/kitti_04_run \
            /genz/odometry /genz/trajectory \
            > /ws/results/logs/bag_record.log 2>&1 &
        REC_PID=\$!

        sleep 2

        ros2 bag play /ws/datasets/kitti_04/kitti_04_bag --rate ${RATE} \
            > /ws/results/logs/bag_play.log 2>&1

        sleep 2
        kill -INT \${REC_PID} 2>/dev/null || true
        wait \${REC_PID} 2>/dev/null || true
        kill -TERM \${LAUNCH_PID} 2>/dev/null || true
        sleep 2
        kill -KILL \${LAUNCH_PID} 2>/dev/null || true
        wait \${LAUNCH_PID} 2>/dev/null || true
    "

echo "Run complete. Recorded bag: ${OUT_BAG}"
echo "Logs saved in: ${LOG_DIR}"

