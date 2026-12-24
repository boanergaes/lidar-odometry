#!/usr/bin/env python3
"""Convert KITTI raw Velodyne .bin scans and timestamps.txt into a ROS 2 (.db3) bag."""

import argparse
from datetime import datetime, timezone
from pathlib import Path
import struct

import numpy as np
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore


def parse_kitti_timestamps(ts_file: Path) -> list[int]:
    """Parse KITTI timestamps.txt lines into integer nanoseconds since epoch."""
    stamps_ns: list[int] = []
    for line in ts_file.read_text().splitlines():
        line = line.strip()
        if not line:
            continue
        # Format: YYYY-MM-DD HH:MM:SS.nnnnnnnnn
        date_part, frac_part = line.split(".")
        dt = datetime.strptime(date_part, "%Y-%m-%d %H:%M:%S").replace(tzinfo=timezone.utc)
        sec = int(dt.timestamp())
        nsec = int(frac_part.ljust(9, "0")[:9])
        stamps_ns.append(sec * 1_000_000_000 + nsec)
    return stamps_ns


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert KITTI raw Velodyne scans to ROS 2 bag.")
    parser.add_argument("--kitti-dir", required=True, help="Path to 2011_09_30_drive_0016_sync")
    parser.add_argument("--out-bag", required=True, help="Output ROS 2 bag directory")
    parser.add_argument("--topic", default="/velodyne_points", help="PointCloud2 topic name")
    parser.add_argument("--frame-id", default="velodyne", help="TF frame_id")
    args = parser.parse_args()

    kitti_dir = Path(args.kitti_dir)
    velo_dir = kitti_dir / "velodyne_points"
    bin_files = sorted((velo_dir / "data").glob("*.bin"))
    stamps_ns = parse_kitti_timestamps(velo_dir / "timestamps.txt")

    if len(bin_files) != len(stamps_ns):
        raise RuntimeError(f"Mismatch: {len(bin_files)} .bin files vs {len(stamps_ns)} timestamps")

    typestore = get_typestore(Stores.ROS2_HUMBLE)
    PointCloud2 = typestore.types["sensor_msgs/msg/PointCloud2"]
    PointField = typestore.types["sensor_msgs/msg/PointField"]
    Header = typestore.types["std_msgs/msg/Header"]
    Time = typestore.types["builtin_interfaces/msg/Time"]

    fields = [
        PointField(name="x", offset=0, datatype=7, count=1),
        PointField(name="y", offset=4, datatype=7, count=1),
        PointField(name="z", offset=8, datatype=7, count=1),
        PointField(name="intensity", offset=12, datatype=7, count=1),
    ]

    out_bag = Path(args.out_bag)
    if out_bag.exists():
        raise FileExistsError(f"Output bag directory already exists: {out_bag}")

    with Writer(out_bag, version=8) as writer:
        conn = writer.add_connection(args.topic, PointCloud2.__msgtype__, typestore=typestore)
        for idx, (bin_path, ts_ns) in enumerate(zip(bin_files, stamps_ns)):
            pts = np.fromfile(bin_path, dtype=np.float32).reshape(-1, 4)
            sec = ts_ns // 1_000_000_000
            nanosec = ts_ns % 1_000_000_000
            msg = PointCloud2(
                header=Header(stamp=Time(sec=sec, nanosec=nanosec), frame_id=args.frame_id),
                height=1,
                width=pts.shape[0],
                fields=fields,
                is_bigendian=False,
                point_step=16,
                row_step=16 * pts.shape[0],
                data=np.frombuffer(pts.tobytes(), dtype=np.uint8),
                is_dense=True,
            )
            writer.write(conn, ts_ns, typestore.serialize_cdr(msg, PointCloud2.__msgtype__))
            if (idx + 1) % 50 == 0 or idx + 1 == len(bin_files):
                print(f"Converted {idx + 1}/{len(bin_files)} scans")


if __name__ == "__main__":
    main()

