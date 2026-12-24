# Experiment Log

## Run 0 — Environment & Build Verification
- **Date:** 2026-12-24
- **Host:** HP EliteBook x360 1030 G4, Fedora 44 Workstation, Intel Core i7-8665U, 15 GiB RAM, Intel UHD Graphics 620.
- **Container:** `genz-icp-ros2:humble` (Ubuntu 22.04.5 LTS, ROS 2 Humble, `g++ 11.4.0`, `evo 1.38.0`, `rosbags 0.11.11`, `scipy 1.15.3`).
- **GenZ-ICP Commit:** `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`.
- **Build Result:** `colcon build --packages-select genz_icp --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install` succeeded in 2m 23s.
- **Launch Smoke Test:** `odometry_node` initialized cleanly.

## Run 1 — KITTI Odometry Seq. 04 (`--rate 1.0`, headless)
- **Observation:** Only 50 of 279 scans were processed due to `KeepLast(1)` QoS dropping scans when real-time 10 Hz playback exceeded CPU processing speed (~0.5 s/scan).
- **Resolution:** Updated `scripts/run_odometry.sh` default playback rate to `--rate 0.2` (2 Hz) and switched `ros2 launch` shutdown to `SIGTERM`.

## Run 2 — KITTI Odometry Seq. 04 (`--rate 0.2`, headless)
- **Bag:** `datasets/kitti_04/kitti_04_bag` (279 `/velodyne_points` scans, 28.94 s).
- **Processed Scans:** `275` estimated poses exported to `results/trajectories/genz_icp_kitti_04.txt`.
- **Ground Truth:** `271` poses from `04.txt` transformed to `velodyne` frame in `results/trajectories/kitti_04_gt.txt`.
- **Evaluation (`evo`):**
  - `ate_se3`: RMSE = `0.366490 m`, Mean = `0.311064 m`, Median = `0.260267 m`, Std = `0.193789 m`, Min = `0.103607 m`, Max = `1.745501 m`
  - `rpe_10m`: RMSE = `0.253778 m`, Mean = `0.143125 m`, Median = `0.108896 m`, Std = `0.209568 m`, Min = `0.028271 m`, Max = `1.334049 m`
  - `rpe_10f` (~1.0 s): RMSE = `0.301653 m`, Mean = `0.186735 m`, Median = `0.142384 m`, Std = `0.236906 m`, Min = `0.021599 m`, Max = `1.328530 m`
