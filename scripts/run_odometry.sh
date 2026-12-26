#!/usr/bin/env bash
set -euo pipefail

# Run GenZ-ICP on KITTI Seq. 04 inside the ROS 2 Humble Podman container with
# run-specific output isolation and deterministic startup synchronization.
# Usage: ./scripts/run_odometry.sh [--no-viz] [--rate 0.2] [--run-id my_run]

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAG_DIR="${ROOT_DIR}/datasets/kitti_04/kitti_04_bag"
VISUALIZE="true"
RATE="0.2"
RUN_ID=""
CONFIG_FILE="kitti.yaml"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --no-viz) VISUALIZE="false"; shift ;;
        --rate) RATE="$2"; shift 2 ;;
        --run-id) RUN_ID="$2"; shift 2 ;;
        --config) CONFIG_FILE="$2"; shift 2 ;;
        *) echo "Unknown arg: $1"; exit 1 ;;
    esac
done

if [ -z "${RUN_ID}" ]; then
    RATE_TAG="${RATE//./p}"
    RUN_ID="kitti_04_r${RATE_TAG}_$(date +%Y%m%d_%H%M%S)"
fi

RUN_DIR="${ROOT_DIR}/results/runs/${RUN_ID}"
OUT_BAG="${RUN_DIR}/bag"
LOG_DIR="${RUN_DIR}/logs"

if [ ! -d "${BAG_DIR}" ]; then
    echo "Error: ROS 2 bag not found at ${BAG_DIR}. Run scripts/kitti_to_ros2bag.py first."
    exit 1
fi

mkdir -p "${LOG_DIR}"
rm -rf "${OUT_BAG}"
if [ -f "${ROOT_DIR}/${CONFIG_FILE}" ]; then
    cp "${ROOT_DIR}/${CONFIG_FILE}" "${RUN_DIR}/experiment.yaml"
    CONFIG_CONT="/ws/${CONFIG_FILE}"
elif [ -f "${CONFIG_FILE}" ]; then
    cp "${CONFIG_FILE}" "${RUN_DIR}/experiment.yaml"
    CONFIG_CONT="${CONFIG_FILE}"
else
    cp "${ROOT_DIR}/config/experiment.yaml" "${RUN_DIR}/experiment.yaml"
    CONFIG_CONT="${CONFIG_FILE}"
fi

GUI_ARGS=()
if [ "${VISUALIZE}" = "true" ]; then
    xhost +local: 2>/dev/null || true
    GUI_ARGS=(-e "DISPLAY=${DISPLAY:-:0}" -v /tmp/.X11-unix:/tmp/.X11-unix:rw --device /dev/dri)
fi

echo "Starting run: ${RUN_ID} (rate=${RATE}, visualize=${VISUALIZE})"

podman run --rm --security-opt label=disable \
    "${GUI_ARGS[@]}" \
    -v "${ROOT_DIR}:/ws" -w /ws genz-icp-ros2:humble \
    bash -c "
        set -eo pipefail
        source /opt/ros/humble/setup.bash
        source /ws/install/setup.bash

        # Launch GenZ-ICP odometry_node with debug clouds enabled, and our custom rviz/odometry.rviz when visualize=true
        ros2 run genz_icp odometry_node --ros-args \
            -p config_file:=${CONFIG_CONT} \
            -p visualize:=true \
            -r pointcloud_topic:=/velodyne_points \
            > /ws/results/runs/${RUN_ID}/logs/genz_icp_node.log 2>&1 &
        LAUNCH_PID=\$!

        RVIZ_PID=''
        if [ '${VISUALIZE}' = 'true' ]; then
            rviz2 -d /ws/rviz/odometry.rviz \
                > /ws/results/runs/${RUN_ID}/logs/rviz2.log 2>&1 &
            RVIZ_PID=\$!
        fi

        # Wait deterministically until /odometry_node is up and subscribed to /velodyne_points
        echo 'Waiting for /odometry_node and /velodyne_points subscription...'
        for i in \$(seq 1 60); do
            if ros2 node list 2>/dev/null | grep -q '/odometry_node'; then
                SUB_CNT=\$(ros2 topic info /velodyne_points 2>/dev/null | awk '/Subscription count:/ {print \$3}' || echo 0)
                if [ \"\${SUB_CNT:-0}\" -ge 1 ]; then
                    echo \"/odometry_node subscribed to /velodyne_points (attempt \$i)\"
                    break
                fi
            fi
            sleep 0.5
        done

        # Start ros2 bag record and wait until it is subscribed to /genz/odometry
        ros2 bag record -o /ws/results/runs/${RUN_ID}/bag \
            /genz/odometry /genz/trajectory \
            > /ws/results/runs/${RUN_ID}/logs/bag_record.log 2>&1 &
        REC_PID=\$!

        echo 'Waiting for ros2 bag record to subscribe to /genz/odometry...'
        for i in \$(seq 1 60); do
            REC_CNT=\$(ros2 topic info /genz/odometry 2>/dev/null | awk '/Subscription count:/ {print \$3}' || echo 0)
            if [ \"\${REC_CNT:-0}\" -ge 1 ]; then
                echo \"Recorder subscribed to /genz/odometry (attempt \$i)\"
                break
            fi
            sleep 0.5
        done

        sleep 0.5
        echo 'Starting bag playback...'
        ros2 bag play /ws/datasets/kitti_04/kitti_04_bag --rate ${RATE} \
            > /ws/results/runs/${RUN_ID}/logs/bag_play.log 2>&1

        sleep 2
        kill -INT \${REC_PID} 2>/dev/null || true
        wait \${REC_PID} 2>/dev/null || true
        if [ -n \"\${RVIZ_PID}\" ]; then
            kill -TERM \${RVIZ_PID} 2>/dev/null || true
            wait \${RVIZ_PID} 2>/dev/null || true
        fi
        kill -TERM \${LAUNCH_PID} 2>/dev/null || true
        sleep 2
        kill -KILL \${LAUNCH_PID} 2>/dev/null || true
        wait \${LAUNCH_PID} 2>/dev/null || true
    "

echo "Run ${RUN_ID} complete."
echo "  Bag:  ${OUT_BAG}"
echo "  Logs: ${LOG_DIR}"
