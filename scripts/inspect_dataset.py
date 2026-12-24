#!/usr/bin/env python3
"""Inspect the converted KITTI Seq. 04 ROS 2 bag and ground truth."""

import argparse
from pathlib import Path

from rosbags.rosbag2 import Reader


def main() -> None:
    parser = argparse.ArgumentParser(description="Inspect ROS 2 bag topics, counts, and duration.")
    parser.add_argument("--bag", default="datasets/kitti_04/kitti_04_bag", help="Path to ROS 2 bag dir")
    args = parser.parse_args()

    bag_dir = Path(args.bag)
    with Reader(bag_dir) as reader:
        print(f"Bag: {bag_dir}")
        print(f"Duration: {reader.duration * 1e-9:.2f} s")
        print(f"Message count: {reader.message_count}")
        print("Topics:")
        for conn in reader.connections:
            print(f"  - {conn.topic} [{conn.msgtype}] ({conn.msgcount} msgs)")


if __name__ == "__main__":
    main()

