#!/usr/bin/env bash
set -euo pipefail

# Download KITTI Odometry Seq. 04 (2011_09_30_drive_0016_sync, 271 frames, 1.05 GiB)
# + official calibration (2011_09_30_calib.zip, 4 KB)
# + official ground truth poses (data_odometry_poses.zip, 1.3 MB)
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATA_DIR="${ROOT_DIR}/datasets/kitti_04"
mkdir -p "${DATA_DIR}"

echo "[1/3] Downloading KITTI official ground truth poses (1.3 MB)..."
if [ ! -f "${DATA_DIR}/data_odometry_poses.zip" ]; then
    curl -fL "https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_poses.zip" \
        -o "${DATA_DIR}/data_odometry_poses.zip"
fi
unzip -qn "${DATA_DIR}/data_odometry_poses.zip" -d "${DATA_DIR}/gt"

echo "[2/3] Downloading KITTI 2011_09_30 calibration (4 KB)..."
if [ ! -f "${DATA_DIR}/2011_09_30_calib.zip" ]; then
    curl -fL "https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/2011_09_30_calib.zip" \
        -o "${DATA_DIR}/2011_09_30_calib.zip"
fi
unzip -qn "${DATA_DIR}/2011_09_30_calib.zip" -d "${DATA_DIR}"

echo "[3/3] Downloading KITTI Seq. 04 raw synchronized data (2011_09_30_drive_0016_sync.zip, ~1.05 GiB)..."
if [ ! -f "${DATA_DIR}/2011_09_30_drive_0016_sync.zip" ]; then
    curl -fL -C - "https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/2011_09_30_drive_0016/2011_09_30_drive_0016_sync.zip" \
        -o "${DATA_DIR}/2011_09_30_drive_0016_sync.zip"
fi
unzip -qn "${DATA_DIR}/2011_09_30_drive_0016_sync.zip" -d "${DATA_DIR}"

echo "Done. Files in ${DATA_DIR}:"
ls -lh "${DATA_DIR}"
