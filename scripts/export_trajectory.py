#!/usr/bin/env python3
"""Export GenZ-ICP /genz/odometry and KITTI 04 ground truth to TUM format."""

import argparse
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore


def rotmat_to_quat(R: np.ndarray) -> np.ndarray:
    """Convert 3x3 rotation matrix to unit quaternion [qx, qy, qz, qw]."""
    tr = np.trace(R)
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    return np.array([qx, qy, qz, qw], dtype=np.float64)


def parse_kitti_timestamps(ts_file: Path) -> list[float]:
    stamps: list[float] = []
    for line in ts_file.read_text().splitlines():
        line = line.strip()
        if not line:
            continue
        date_part, frac_part = line.split(".")
        dt = datetime.strptime(date_part, "%Y-%m-%d %H:%M:%S").replace(tzinfo=timezone.utc)
        stamps.append(dt.timestamp() + float("0." + frac_part))
    return stamps


def load_velo_to_cam(calib_file: Path) -> np.ndarray:
    """Load 4x4 T_cam0_velo from KITTI calib_velo_to_cam.txt."""
    vals = {}
    for line in calib_file.read_text().splitlines():
        if ":" not in line:
            continue
        k, v = line.split(":", 1)
        vals[k.strip()] = v.strip()
    R = np.fromstring(vals["R"], sep=" ").reshape(3, 3)
    t = np.fromstring(vals["T"], sep=" ").reshape(3, 1)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3:4] = t
    return T


def export_estimated_tum(bag_dir: Path, out_tum: Path) -> int:
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    rows: list[str] = []
    with Reader(bag_dir) as reader:
        conns = [c for c in reader.connections if c.topic == "/genz/odometry"]
        if not conns:
            raise RuntimeError(f"Topic /genz/odometry not found in {bag_dir}")
        for conn, _, rawdata in reader.messages(connections=conns):
            msg = typestore.deserialize_cdr(rawdata, conn.msgtype)
            ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            rows.append(f"{ts:.9f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}")
    out_tum.parent.mkdir(parents=True, exist_ok=True)
    out_tum.write_text("\n".join(rows) + "\n")
    return len(rows)


def export_kitti_gt_tum(poses_file: Path, ts_file: Path, calib_file: Path, out_tum: Path) -> int:
    stamps = parse_kitti_timestamps(ts_file)
    pose_lines = [l.strip() for l in poses_file.read_text().splitlines() if l.strip()]
    # KITTI Odometry Seq. 04 uses frames 000000-000270 (271 poses) from the 279-frame raw drive
    stamps = stamps[:len(pose_lines)]
    if len(stamps) != len(pose_lines):
        raise RuntimeError(f"GT mismatch: {len(stamps)} timestamps vs {len(pose_lines)} poses")

    # KITTI poses are T_cam0_0_to_cam0_i. Convert to Velodyne frame: T_velo_0_to_velo_i
    T_cam_velo = load_velo_to_cam(calib_file)
    T_velo_cam = np.linalg.inv(T_cam_velo)

    rows: list[str] = []
    for ts, line in zip(stamps, pose_lines):
        mat = np.fromstring(line, sep=" ").reshape(3, 4)
        T_cam = np.eye(4)
        T_cam[:3, :4] = mat
        T_velo = T_velo_cam @ T_cam @ T_cam_velo
        t = T_velo[:3, 3]
        q = rotmat_to_quat(T_velo[:3, :3])  # x, y, z, w
        rows.append(f"{ts:.9f} {t[0]:.6f} {t[1]:.6f} {t[2]:.6f} {q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}")

    out_tum.parent.mkdir(parents=True, exist_ok=True)
    out_tum.write_text("\n".join(rows) + "\n")
    return len(rows)


def main() -> None:
    parser = argparse.ArgumentParser(description="Export estimated and GT trajectories to TUM format.")
    parser.add_argument("--bag", required=True, help="Recorded ROS 2 output bag directory")
    parser.add_argument("--gt-poses", required=True, help="KITTI GT poses file (e.g. 04.txt)")
    parser.add_argument("--timestamps", required=True, help="KITTI velodyne timestamps.txt")
    parser.add_argument("--calib", required=True, help="KITTI calib_velo_to_cam.txt")
    parser.add_argument("--out-est", required=True, help="Output estimated TUM file")
    parser.add_argument("--out-gt", required=True, help="Output GT TUM file")
    args = parser.parse_args()

    n_est = export_estimated_tum(Path(args.bag), Path(args.out_est))
    n_gt = export_kitti_gt_tum(Path(args.gt_poses), Path(args.timestamps), Path(args.calib), Path(args.out_gt))
    print(f"Exported {n_est} estimated poses -> {args.out_est}")
    print(f"Exported {n_gt} ground-truth poses -> {args.out_gt}")


if __name__ == "__main__":
    main()

