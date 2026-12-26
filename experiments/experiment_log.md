# Experiment Log

## Run 0 — Environment & Build Verification
- **Date:** 2026-12-24
- **Host:** HP EliteBook x360 1030 G4, Fedora 44 Workstation, Intel Core i7-8665U, 15 GiB RAM, Intel UHD Graphics 620.
- **Container:** `genz-icp-ros2:humble` (Ubuntu 22.04.5 LTS, ROS 2 Humble, `g++ 11.4.0`, `evo 1.38.0`, `rosbags 0.11.11`, `scipy 1.15.3`).
- **GenZ-ICP Commit:** `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`.
- **Build Result:** `colcon build --packages-select genz_icp --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install` succeeded in 2m 23s.

## Phase 1 Audit — Dataset, Timestamp & Calibration Consistency
1. **279 input messages vs. 271 GT poses:**
   - Raw `2011_09_30_drive_0016_sync` contains `279` synchronized Velodyne & `image_00` frames (`000000–000278`, `1317383440.349304438` to `1317383469.290690660`, duration `28.941 s`).
   - Official KITTI Odometry `Seq. 04` (`04.txt`) defines the benchmark sequence as frames **`000000–000270`** (`271` poses).
2. **Calibration Transformation (`calib_velo_to_cam.txt`):**
   - Verified $T^{V_0}_{V_k} = T_{\text{cam\_velo}}^{-1} \, T^{C_0}_{C_k} \, T_{\text{cam\_velo}}$ yields `[393.562, 3.091, 6.844] m` at frame 270 (`+X` forward).

## Run 2 — Clean Isolated Baseline (`kitti_04_baseline_r0p2`)
- **Date:** 2026-12-26
- **Config:** `results/runs/kitti_04_baseline_r0p2/experiment.yaml` (`voxel_size: 0.6`, `--rate 0.2`, `visualize=true` with `rviz/odometry.rviz` `Target Frame: velodyne`).
- **Recorded Bag:** `271` `/genz/odometry` and `271` `/genz/trajectory` messages (`542` total).
- **Audited Evaluation (`263` valid matched pairs, `docs/trajectory_association_audit.md`):**
  - `ate_se3`: RMSE = `0.367893 m`, Mean = `0.313037 m`, Median = `0.263946 m`, Std = `0.193270 m`, Min = `0.105768 m`, Max = `1.745520 m`
  - `rpe_10m`: RMSE = `0.253966 m`, Mean = `0.143689 m`, Median = `0.102948 m`, Std = `0.209409 m`, Min = `0.028271 m`, Max = `1.334049 m`
  - `rpe_10f` (~1.0 s): RMSE = `0.304453 m`, Mean = `0.191498 m`, Median = `0.151725 m`, Std = `0.236685 m`, Min = `0.021599 m`, Max = `1.328530 m`

## Run 3 — Part 6 Voxel Size Sensitivity (`kitti_04_voxel0p3_r0p2`)
- **Date:** 2026-12-26
- **Config:** `config/experiment_voxel0p3.yaml` (`voxel_size: 0.3`, `--rate 0.2`, headless).
- **Recorded Bag:** `157` `/genz/odometry` messages (`154` matched GT pairs) — finer voxelization increased per-scan CPU load beyond `0.5 s`, dropping ~44% of scans under `KeepLast(1)`.
- **Evaluation:** `ate_se3` RMSE = `32.624861 m` (Max = `98.027352 m`), `rpe_10m` RMSE = `9.012439 m`, `rpe_10f` RMSE = `14.723824 m`.

## Run 4 — Part 6 Controlled Voxel Size Sensitivity (`kitti_04_voxel1p0_r0p2`)
- **Date:** 2026-12-26
- **Config:** `config/experiment_voxel1p0.yaml` (`voxel_size: 1.0`, `--rate 0.2`, headless).
- **Recorded Bag:** `267` `/genz/odometry` messages (`260` matched GT pairs).
- **Evaluation:** `ate_se3` RMSE = `0.296053 m` (Mean = `0.255829 m`, Median = `0.227875 m`, Max = `0.926272 m`), `rpe_10m` RMSE = `0.120937 m`, `rpe_10f` RMSE = `0.163283 m`.
