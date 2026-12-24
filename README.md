# Odometry from Papers to Real Data — Combination 9 (GenZ-ICP & Point-LIO)

## 1. Project Overview
This repository documents and reproduces a real ROS 2 LiDAR odometry experiment for the university assignment **"Odometry from Papers to Real Data"** (Combination 9 — LiDAR group). It includes full paper analyses, dataset investigation, an isolated Ubuntu 22.04 + ROS 2 Humble container environment, the official GenZ-ICP implementation, automated bag conversion, trajectory export, `evo` ATE/RPE evaluation, and plots.

## 2. Selected Combination & Papers
- **Combination 9 (LiDAR Group):**
  - **Paper 1 (Assignment Paper 2):** Daehan Lee, Hyungtae Lim, and Soohee Han, *"GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting,"* *IEEE Robotics and Automation Letters*, vol. 10, no. 1, pp. 152–159, Jan. 2025. DOI: `10.1109/LRA.2024.3498779`.
  - **Paper 2 (Assignment Paper 5):** Dongjiao He, Wei Xu, Nan Chen, Fanze Kong, Chongjian Yuan, and Fu Zhang, *"Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry,"* *Advanced Intelligent Systems*, vol. 5, no. 7, art. 2200459, Jul. 2023. DOI: `10.1002/aisy.202200459`.

## 3. Official Repositories
- **GenZ-ICP (Replicated in Part 3):** https://github.com/cocel-postech/genz-icp (pinned submodule at `src/genz-icp`, commit `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`)
- **Point-LIO:** https://github.com/hku-mars/Point-LIO (ROS 1) and https://github.com/dfloreaa/point_lio_ros2 (ROS 2)
- **Evaluation Toolkit:** https://github.com/MichaelGrupp/evo

## 4. System Requirements
- **Tested Host:** HP EliteBook x360 1030 G4, Fedora 44 Workstation, Intel Core i7-8665U (4C/8T @ 1.90 GHz), 15 GiB RAM, Intel UHD Graphics 620.
- **Container Runtime:** Podman (or Docker) with XWayland/`/dev/dri` passthrough for RViz2.
- **Target ROS 2 Environment:** Ubuntu 22.04.5 LTS + ROS 2 Humble (isolated in `environment/Containerfile`).

## 5. Installation & ROS 2 Environment Setup
Build the isolated Ubuntu 22.04 + ROS 2 Humble container (includes `ros-humble-desktop`, `rviz2`, `rosbag2`, `libeigen3-dev`, `rosbags`, `evo`, `numpy`, `scipy`, `matplotlib`):
```bash
podman build -t genz-icp-ros2:humble -f environment/Containerfile environment/
```
See [environment/setup.md](environment/setup.md), [environment/versions.txt](environment/versions.txt), and [environment/dependencies.txt](environment/dependencies.txt) for exact versions.

## 6. Dataset Download & Directory Structure
Download **KITTI Odometry `Seq. 04`** (`2011_09_30_drive_0016_sync`, 279 Velodyne HDL-64E scans, calibration, and official `04.txt` ground truth):
```bash
./scripts/download_dataset.sh
```
Convert the raw `.bin` scans and `timestamps.txt` into a ROS 2 `.db3` bag:
```bash
podman run --rm --security-opt label=disable -v "$(pwd):/ws" -w /ws genz-icp-ros2:humble \
  python3 /ws/scripts/kitti_to_ros2bag.py \
  --kitti-dir /ws/datasets/kitti_04/2011_09_30/2011_09_30_drive_0016_sync \
  --out-bag /ws/datasets/kitti_04/kitti_04_bag
```
Inspect the bag:
```bash
podman run --rm --security-opt label=disable -v "$(pwd):/ws" -w /ws genz-icp-ros2:humble \
  python3 /ws/scripts/inspect_dataset.py --bag /ws/datasets/kitti_04/kitti_04_bag
```

## 7. Build Instructions
```bash
git submodule update --init --recursive
podman run --rm --security-opt label=disable -v "$(pwd):/ws" -w /ws genz-icp-ros2:humble \
  bash -c "source /opt/ros/humble/setup.bash && colcon build --packages-select genz_icp --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install"
```

## 8. Configuration
Experiment parameters are documented in [config/experiment.yaml](config/experiment.yaml), matching `src/genz-icp/ros/config/kitti.yaml` (`topic: /velodyne_points`, `voxel_size: 0.6`, `min_range: 5.0`, `max_range: 100.0`, `planarity_threshold: 0.18`, `desired_num_voxelized_points: 3000`).

## 9. Running the Experiment & RViz2 Visualization
Run GenZ-ICP with RViz2 (`rviz/odometry.rviz`) at `0.2x` playback rate (prevents `KeepLast(1)` frame drops on 4-core laptop CPUs):
```bash
./scripts/run_odometry.sh
```
Or run headless:
```bash
./scripts/run_odometry.sh --no-viz --rate 0.2
```
Recorded output bag: `results/bags/kitti_04_run/`, logs: `results/logs/`.

## 10. Trajectory Export & ATE/RPE Evaluation
Export estimated (`/genz/odometry`) and ground-truth (`04.txt` transformed to Velodyne frame) trajectories to TUM format:
```bash
podman run --rm --security-opt label=disable -v "$(pwd):/ws" -w /ws genz-icp-ros2:humble \
  python3 /ws/scripts/export_trajectory.py \
  --bag /ws/results/bags/kitti_04_run \
  --gt-poses /ws/datasets/kitti_04/gt/dataset/poses/04.txt \
  --timestamps /ws/datasets/kitti_04/2011_09_30/2011_09_30_drive_0016_sync/velodyne_points/timestamps.txt \
  --calib /ws/datasets/kitti_04/2011_09_30/calib_velo_to_cam.txt \
  --out-est /ws/results/trajectories/genz_icp_kitti_04.txt \
  --out-gt /ws/results/trajectories/kitti_04_gt.txt
```
Compute ATE and RPE (10 m and 10 frames) with `evo` and generate plots:
```bash
./scripts/evaluate_trajectory.sh
```

## 11. Results & Plots
- **Trajectories:** `results/trajectories/genz_icp_kitti_04.txt`, `results/trajectories/kitti_04_gt.txt`
- **Metrics:** `results/metrics/summary.csv` and `results/metrics/summary.json`
  - **ATE RMSE (SE(3) aligned):** `0.3665 m` (Mean `0.3111 m`, Median `0.2603 m`)
  - **RPE RMSE (10 m):** `0.2538 m` (Mean `0.1431 m`)
  - **RPE RMSE (10 frames ≈ 1.0 s):** `0.3017 m` (Mean `0.1867 m`)
- **Plots:** `results/plots/` (`trajectory_2d_kitti_04.png`, `trajectory_xy_z_kitti_04.png`, `ape_kitti_04.png`, `rpe_10m_kitti_04.png`, `rpe_10f_kitti_04.png`)

## 12. Troubleshooting & Limitations
- **Frame drops at `--rate 1.0`:** Real-time 10 Hz playback exceeded CPU capacity (~0.5 s/scan), dropping scans under `KeepLast(1)`. Use `--rate 0.2`.
- **`evo` / `scipy` ABI mismatch:** Upgrading `scipy` via `pip` resolves the Ubuntu `apt` `scipy` vs. `numpy 2.2.6` conflict.
- **No common sequence with Point-LIO:** Documented in [docs/dataset_selection.md](docs/dataset_selection.md).

## 13. References & Acknowledgements
1. D. Lee, H. Lim, and S. Han, "GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting," *IEEE Robot. Autom. Lett.*, vol. 10, no. 1, pp. 152–159, Jan. 2025.
2. D. He et al., "Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry," *Adv. Intell. Syst.*, vol. 5, no. 7, art. 2200459, Jul. 2023.
3. A. Geiger et al., "Vision meets robotics: The KITTI dataset," *Int. J. Robot. Res.*, vol. 32, no. 11, pp. 1231–1237, 2013.
4. M. Grupp, "evo: Python package for the evaluation of odometry and SLAM," https://github.com/MichaelGrupp/evo.

