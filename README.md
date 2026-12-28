# Odometry from Papers to Real Data — Combination 9 (GenZ-ICP & FAST-LIVO2)

## 1. Project Overview
This repository contains the complete research, containerized ROS 2 Humble environment, experiment pipeline, evaluation results, and technical report for the university assignment **"Odometry from Papers to Real Data"** (**Combination 9 — LiDAR group**).

## 2. Selected Combination & Papers
- **Paper 1 (Assignment Paper 2 — Replicated in Part 3):** Daehan Lee, Hyungtae Lim, and Soohee Han, *"GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting,"* *IEEE Robotics and Automation Letters*, vol. 10, no. 1, pp. 152–159, Jan. 2025, DOI: `10.1109/LRA.2024.3498779`.
  - Official repository: https://github.com/cocel-postech/genz-icp (pinned submodule at `src/genz-icp`, commit `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`)
- **Paper 2 (Assignment Paper 6):** Chunran Zheng et al., *"FAST-LIVO2: Fast, Direct LiDAR–Inertial–Visual Odometry,"* *IEEE Transactions on Robotics*, vol. 41, pp. 326–346, 2025, DOI: `10.1109/TRO.2024.3502198`.
  - Official / ROS 2 repositories: https://github.com/hku-mars/FAST-LIVO2, `zhwl_1981/FASTLIVO2_ROS2`
- **Evaluation Toolkit:** https://github.com/MichaelGrupp/evo

## 3. System Requirements
- **Tested Host:** HP EliteBook x360 1030 G4, Fedora 44 Workstation, Intel Core i7-8665U (4C/8T @ 1.90 GHz), 15 GiB RAM, Intel UHD Graphics 620.
- **Container Runtime:** Podman (or Docker) with XWayland/`/dev/dri` passthrough for RViz2.
- **Target ROS 2 Environment:** Ubuntu 22.04.5 LTS + ROS 2 Humble (`environment/Containerfile`).

## 4. Installation & Dependencies
Build the isolated Ubuntu 22.04 + ROS 2 Humble container (`ros-humble-desktop`, `rviz2`, `rosbag2`, `libeigen3-dev`, `rosbags==0.11.11`, `evo==1.38.0`, `numpy==2.2.6`, `scipy==1.15.3`, `matplotlib==3.10.9`):
```bash
podman build -t genz-icp-ros2:humble -f environment/Containerfile environment/
```
See [environment/setup.md](environment/setup.md), [environment/versions.txt](environment/versions.txt), and [environment/dependencies.txt](environment/dependencies.txt).

## 5. Dataset Acquisition & Preparation
Download **KITTI Odometry `Seq. 04`** (`2011_09_30_drive_0016_sync`, 279 Velodyne HDL-64E scans, calibration, and official `04.txt` ground truth):
```bash
./scripts/download_dataset.sh
```
Convert raw `.bin` scans and `timestamps.txt` into a ROS 2 `.db3` bag:
```bash
podman run --rm --security-opt label=disable -v "$(pwd):/ws" -w /ws genz-icp-ros2:humble \
  python3 /ws/scripts/kitti_to_ros2bag.py \
  --kitti-dir /ws/datasets/kitti_04/2011_09_30/2011_09_30_drive_0016_sync \
  --out-bag /ws/datasets/kitti_04/kitti_04_bag
```
Inspect the bag (`279` messages, `28.94 s`, `/velodyne_points`):
```bash
podman run --rm --security-opt label=disable -v "$(pwd):/ws" -w /ws genz-icp-ros2:humble \
  python3 /ws/scripts/inspect_dataset.py --bag /ws/datasets/kitti_04/kitti_04_bag
```

## 6. Build Instructions
```bash
git submodule update --init --recursive
podman run --rm --security-opt label=disable -v "$(pwd):/ws" -w /ws genz-icp-ros2:humble \
  bash -c "source /opt/ros/humble/setup.bash && colcon build --packages-select genz_icp --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install"
```

## 7. Running GenZ-ICP & Reproducing the Baseline
- **Baseline configuration:** [config/experiment.yaml](config/experiment.yaml) (matches `src/genz-icp/ros/config/kitti.yaml`: `voxel_size: 0.6`, `min_range: 5.0`, `max_range: 100.0`, `desired_num_voxelized_points: 3000`, `planarity_threshold: 0.18`, `max_points_per_voxel: 3`).
- **RViz2 configuration:** [rviz/odometry.rviz](rviz/odometry.rviz) (`Fixed Frame: odom`, `Target Frame: velodyne`).

Reproduce the baseline run at `0.2x` playback rate (with live RViz2, or add `--no-viz` for headless):
```bash
./scripts/run_odometry.sh --rate 0.2 --run-id kitti_04_baseline_r0p2
```

## 8. Trajectory Evaluation & Plot Generation
Export trajectories and compute ATE (`evo_ape`) and RPE (`evo_rpe` at `10 m` and `10 frames`) + plots:
```bash
./scripts/evaluate_trajectory.sh --run-id kitti_04_baseline_r0p2
```

## 9. Reproducing Part 6 Additional Analysis (Voxel Size Sensitivity)
Run the two isolated voxel-size sensitivity experiments (`voxel_size: 0.3` and `voxel_size: 1.0`):
```bash
./scripts/run_odometry.sh --no-viz --rate 0.2 --run-id kitti_04_voxel0p3_r0p2 --config config/experiment_voxel0p3.yaml
./scripts/evaluate_trajectory.sh --run-id kitti_04_voxel0p3_r0p2

./scripts/run_odometry.sh --no-viz --rate 0.2 --run-id kitti_04_voxel1p0_r0p2 --config config/experiment_voxel1p0.yaml
./scripts/evaluate_trajectory.sh --run-id kitti_04_voxel1p0_r0p2
```

## 10. Results Directory Structure & Reported Metrics
Each run is isolated under `results/runs/<run_id>/` (`experiment.yaml`, `trajectories/`, `metrics/`, `plots/`, plus ignored `bag/` and `logs/`):

| Run ID | `voxel_size` | Matched Pairs | ATE RMSE [m] | RPE (10 m) RMSE [m] | RPE (10 f) RMSE [m] |
|---|---|---|---|---|---|
| **`kitti_04_baseline_r0p2`** | `0.6 m` | `263` | **`0.3679`** | **`0.2540`** | **`0.3045`** |
| `kitti_04_voxel1p0_r0p2` | `1.0 m` | `260` | `0.2961` | `0.1209` | `0.1633` |
| `kitti_04_voxel0p3_r0p2` | `0.3 m` | `154` (CPU-dropped) | `32.6249` | `9.0124` | `14.7238` |

- **Technical Report (PDF & Markdown):** [docs/report/odometry_report.pdf](docs/report/odometry_report.pdf) (8 pages total) and [docs/report/odometry_report.md](docs/report/odometry_report.md).
- **Trajectory-Association Audit:** [docs/trajectory_association_audit.md](docs/trajectory_association_audit.md).
- **Screen Recording:** [recordings/Screencast From 2026-12-26 10-11-43.mp4](recordings/Screencast%20From%202026-12-26%2010-11-43.mp4) (1920×1080 H.264 MP4, 2m58s, 93.4 MB, tracked via Git LFS).
- **Bonus Part 5 (Collaborative Handheld Camera Experiment):** Completed with Efrata Melese in [Efrata-Habte/Openvins-handheld](https://github.com/Efrata-Habte/Openvins-handheld) (iPhone 11 monocular-inertial walk with OpenVINS, `62.1 m` loop, `1.26 m` end-point error; summarized in Appendix A of the report).

## 11. Known Limitations & Troubleshooting
- **CPU throughput at real-time (`1.0x`) or fine voxels (`0.3 m`):** `odometry_node` uses `KeepLast(1)` QoS; on a 4-core i7-8665U, `1.0x` playback or `voxel_size: 0.3` drops scans. Use `--rate 0.2` with `voxel_size: 0.6` or `1.0`.
- **Fast-DDS startup frames:** Frames `000000–000001` were missed during `ros2 bag play` publisher startup; `evo` cleanly excludes unmatched frames via `--t_max_diff 0.001`.

## 12. References
1. D. Lee, H. Lim, and S. Han, "GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting," *IEEE Robot. Autom. Lett.*, vol. 10, no. 1, pp. 152–159, Jan. 2025.
2. C. Zheng et al., "FAST-LIVO2: Fast, Direct LiDAR–Inertial–Visual Odometry," *IEEE Trans. Robot.*, vol. 41, pp. 326–346, 2025.
3. A. Geiger et al., "Vision meets robotics: The KITTI dataset," *Int. J. Robot. Res.*, vol. 32, no. 11, pp. 1231–1237, 2013.
4. M. Grupp, "evo: Python package for the evaluation of odometry and SLAM," https://github.com/MichaelGrupp/evo.
