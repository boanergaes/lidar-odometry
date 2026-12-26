# Replication Target Decision (Combination 9)

## Decision

We select **GenZ-ICP** (`cocel-postech/genz-icp`, Paper 2) as the Part 3 replication target over **FAST-LIVO2** (`hku-mars/FAST-LIVO2` / `zhwl_1981/FASTLIVO2_ROS2`, Paper 6).

---

## Evaluation of Candidates

| Criterion | GenZ-ICP (`cocel-postech/genz-icp`) | FAST-LIVO2 (`hku-mars/FAST-LIVO2` / `FASTLIVO2_ROS2`) |
|---|---|---|
| **Official ROS 2 Support** | First-party ROS 2 package (`genz_icp`) with `colcon` build and `odometry.launch.py` | Community ROS 2 port (`zhwl_1981/FASTLIVO2_ROS2`) of a ROS 1 repo (`hku-mars/FAST-LIVO2`) |
| **Sensor Requirements** | 3D LiDAR only (`sensor_msgs/PointCloud2`) | Hardware-synchronized 3D LiDAR + global-shutter RGB camera + 6-axis IMU |
| **Calibration & Sync Risk** | Low — no cross-sensor extrinsics or hardware sync needed | High — requires pre-calibrated LiDAR–IMU–camera extrinsics (`I_T_L`, `C_T_I`), camera intrinsics, and tight time sync |
| **Dataset & Ground Truth Compatibility** | KITTI Odometry `Seq. 04` (`2011_09_30_drive_0016_sync`) + open `04.txt` GT + official `kitti.yaml` | Requires multi-sensor Hilti/NTU-VIRAL/private bags with synchronized camera + IMU + per-point LiDAR timestamps |
| **Hardware Feasibility (i7-8665U, 15 GiB RAM)** | High — runs cleanly inside Ubuntu 22.04 + ROS 2 Humble container | Lower — unified geometric + photometric voxel map + parallel normal thread requires heavier CPU/memory |

We keep `cocel-postech/genz-icp` intact under `src/genz-icp` as a Git submodule pinned at commit `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`.
