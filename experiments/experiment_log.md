# Experiment Log

## Run 0 — Environment & Build Verification
- **Date:** 2026-12-24
- **Host:** HP EliteBook x360 1030 G4, Fedora 44 Workstation, Intel Core i7-8665U, 15 GiB RAM, Intel UHD Graphics 620.
- **Container:** `genz-icp-ros2:humble` (Ubuntu 22.04.5 LTS, ROS 2 Humble, `g++ 11.4.0`, `evo 1.38.0`, `rosbags 0.11.11`, `scipy 1.15.3`).
- **GenZ-ICP Commit:** `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`.
- **Build Result:** `colcon build --packages-select genz_icp --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install` succeeded in 2m 23s.

## Phase 1 Audit — Dataset, Timestamp & Calibration Consistency
1. **279 input messages vs. 271 GT poses:**
   - Raw `2011_09_30_drive_0016_sync` contains `279` synchronized Velodyne & `image_00` frames (`000000–000278`, `1317383440.349304438` to `1317383469.290690660`, duration `28.941 s`, max LiDAR–camera offset `0.008504 s`).
   - Official KITTI Odometry `Seq. 04` (`04.txt`) defines the benchmark sequence as frames **`000000–000270`** (`271` poses). Frames `000271–000278` are outside the official Odometry GT range.
2. **Calibration Transformation Verification (`calib_velo_to_cam.txt`):**
   - `T_cam_velo` maps 3D points from `velodyne` to `cam0`: `[10, 0, 0]_velo -> [0.0631, -0.0974, 9.6661]_cam0` (`+X_velo` -> `+Z_cam0`).
   - Transforming `04.txt` poses ($T^{C_0}_{C_k}$) into the `velodyne` frame ($T^{V_0}_{V_k}$) requires $T_{\text{cam\_velo}}^{-1} \, T^{C_0}_{C_k} \, T_{\text{cam\_velo}}$, yielding `[393.562, 3.091, 6.844] m` at frame 270 (`+X` forward, matching GenZ-ICP).
3. **Why earlier `--rate 0.2` produced 275 poses:**
   - Missing input frame indices were `[0, 1, 177, 209]` (frames `0, 1` lost to Fast-DDS publisher startup discovery; `177, 209` dropped mid-run under `KeepLast(1)`).

## Run 1 & Screen-Recorded Run (Preserved Legacy Outputs)
- Legacy `results/trajectories/genz_icp_kitti_04.txt` (`275` poses, `0.3665 m` ATE RMSE) and `results/bags/kitti_04_run` (`198` poses at `--rate 0.5`, `0.7704 m` ATE RMSE) are preserved separately from the new run-isolated `results/runs/` directory.

## Run 2 — Clean Isolated Baseline (`kitti_04_baseline_r0p2`)
- **Date:** 2026-12-26
- **Config:** `results/runs/kitti_04_baseline_r0p2/experiment.yaml` (`--rate 0.2`, `visualize=true` with `rviz/odometry.rviz` `Target Frame: velodyne`).
- **Startup Handshake:** `/odometry_node` subscribed to `/velodyne_points` (attempt 1) and `ros2 bag record` subscribed to `/genz/odometry` (attempt 1) before playback started.
- **Recorded Bag:** `results/runs/kitti_04_baseline_r0p2/bag` — `271` `/genz/odometry` and `271` `/genz/trajectory` messages (`542` total).
- **Initial Frames Note:** Frames `000000` and `000001` (`1317383440.3493`, `1317383440.4535`) were still missed during `ros2 bag play` Fast-DDS publisher discovery; first estimated pose is at `1317383440.557621956` (frame `000002`).
- **Evaluation (`evo`, SE(3) Umeyama aligned):**
  - `ate_se3`: RMSE = `0.367893 m`, Mean = `0.313037 m`, Median = `0.263946 m`, Std = `0.193270 m`, Min = `0.105768 m`, Max = `1.745520 m`
  - `rpe_10m`: RMSE = `0.253966 m`, Mean = `0.143689 m`, Median = `0.102948 m`, Std = `0.209409 m`, Min = `0.028271 m`, Max = `1.334049 m`
  - `rpe_10f` (~1.0 s): RMSE = `0.304453 m`, Mean = `0.191498 m`, Median = `0.151725 m`, Std = `0.236685 m`, Min = `0.021599 m`, Max = `1.328530 m`
