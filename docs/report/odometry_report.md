# Odometry from Papers to Real Data

**Student Name:** [Your Name]  
**Student ID:** [Your Student ID]  
**Date:** December 24, 2026  
**Combination:** Combination 9 — LiDAR Group  
**Paper 1 (Assignment Paper 2):** *GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting* (Daehan Lee et al., *IEEE RA-L*, Jan. 2025)  
**Paper 2 (Assignment Paper 5):** *Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry* (Dongjiao He et al., *Advanced Intelligent Systems*, Jul. 2023)

---

## Abstract

This report investigates and compares two modern LiDAR-based odometry frameworks—**GenZ-ICP** (LiDAR-only) and **Point-LIO** (LiDAR-inertial)—and presents a reproducible ROS 2 replication of GenZ-ICP on real benchmark data. Because the two papers share no common benchmark sequence and Point-LIO requires hardware-synchronized IMU streams with per-point timestamps, GenZ-ICP (`cocel-postech/genz-icp`, commit `ba0e648f`) was replicated inside an isolated Ubuntu 22.04 / ROS 2 Humble Podman container on **KITTI Odometry `Seq. 04`** (`2011_09_30_drive_0016_sync`, 394 m straight urban road). Across 275 registered scans evaluated against official KITTI ground truth using `evo` (SE(3) Umeyama alignment), GenZ-ICP achieved an **ATE RMSE of 0.3665 m** (mean `0.3111 m`, median `0.2603 m`), a **10 m RPE RMSE of 0.2538 m**, and a **10-frame (~1.0 s) RPE RMSE of 0.3017 m**.

---

## 1. Introduction

Odometry—estimating a robot's 6-DoF pose over time from onboard sensors—is foundational for autonomous navigation, mapping, and control. In GPS-denied or visually challenging environments, 3D LiDAR odometry is widely favored for its direct metric range measurements and invariance to ambient lighting.

This project studies **Combination 9 (LiDAR group)**:
1. **GenZ-ICP** [1], a LiDAR-only scan-to-map ICP method that adaptively weights point-to-plane and point-to-point residuals to generalize across structured/unstructured scenes and resist one-directional corridor degeneracy.
2. **Point-LIO** [2], a tightly coupled, point-by-point iterated Extended Kalman Filter (iEKF) LiDAR-inertial odometry framework that achieves 4–8 kHz output bandwidth and survives aggressive motions and IMU saturation.

The scope covers theoretical fundamentals of visual and LiDAR odometry, structured analysis of both papers, dataset investigation, containerized ROS 2 replication of GenZ-ICP on KITTI `Seq. 04`, quantitative `evo` evaluation (ATE and RPE), and a comparative discussion of both methods.

---

## 2. Background

### 2.1 Visual Odometry (VO)
Visual odometry estimates ego-motion from sequential camera frames (monocular, stereo, or RGB-D). Feature-based VO extracts keypoints (e.g., ORB, Shi-Tomasi) and tracks/matches them across frames, while direct VO minimizes photometric intensity errors. Motion is recovered via epipolar geometry or Perspective-n-Point (PnP) and chained incrementally ($T_k = T_{k-1}\Delta T$). Drift arises from pixel noise, rolling-shutter distortion, outlier correspondences, and monocular scale ambiguity. Pure VO uses only images; fusing an IMU yields Visual-Inertial Odometry (VIO), which constrains rotation, recovers metric scale, and bridges brief visual dropouts. VO typically fails in dark, textureless, or motion-blurred scenes (e.g., blank corridors).

### 2.2 LiDAR Odometry (LO)
LiDAR odometry aligns sequential 3D point clouds (10–20 Hz) to estimate rigid-body motion directly in metric scale. Raw scans are voxel-downsampled and registered against a local map via Iterative Closest Point (ICP) variants—point-to-point, point-to-plane, or G-ICP—using nonlinear least squares, then accumulated sequentially. Drift stems from sparse distant returns, noisy normal estimates in unstructured scenes, dynamic obstacles, and uncompensated intra-scan motion distortion. Pure LO uses only LiDAR; fusing an IMU yields LiDAR-Inertial Odometry (LIO), which provides high-rate motion priors for deskewing and fast rotations. LO typically fails under **geometric degeneracy** (e.g., long featureless corridors) where missing constraints along an axis make the registration Hessian ill-conditioned.

---

## 3. The Two Papers

### 3.1 GenZ-ICP [1]
- **Problem Addressed:** Single-metric ICP fails across diverse scenes: point-to-point lacks accuracy in structured environments, whereas point-to-plane degrades in noisy unstructured scenes and diverges in corridor-like degenerate environments.
- **Method (5 Steps):** (1) Transform the current scan into the map frame using prior odometry; (2) classify each scan-to-map correspondence as planar or non-planar via neighbor count ($\tau_{\text{num}}$) and PCA local surface variation $\frac{\lambda_3}{\lambda_1+\lambda_2+\lambda_3} < \tau_{\text{planar}}$; (3) assign linearized point-to-plane residuals $e_{\text{pl}}$ to planar pairs and point-to-point residuals $e_{\text{po}}$ to non-planar pairs; (4) compute adaptive weight $\alpha = \frac{N_{\text{pl}}}{N_{\text{pl}}+N_{\text{po}}}$ and minimize $\alpha \sum \|e_{\text{pl}}\|^2 + (1-\alpha)\sum \|e_{\text{po}}\|^2$; (5) solve the well-conditioned linear least-squares system iteratively and update the local map.
- **Sensors & Datasets:** 3D LiDAR only (Ouster OS1-64, Velodyne HDL-64E/VLP-16, Hesai PandarXT-32). Evaluated on Newer College (`short`, `long`), MulRan (`KAIST`, `DCC`, `Riverside`, `Sejong`), KITTI (`00–10`), HILTI-Oxford (`Exp07`), Ground-Challenge (`Corridor1`, `Corridor2`), and SubT-MRS (`Long_Corridor`).
- **Metrics:** Relative Translational Error (%) for KITTI/MulRan/Newer College; APE [m] and RPE [m] via `evo` for Ground-Challenge and SubT-MRS; HILTI Score; translational Hessian condition number.
- **Main Results:** `0.46%` / `0.94%` on Newer College `short`/`long` (Table I, p. 5); `2.27%` (`KAIST`), `4.62%` (`Sejong`) on MulRan (Table II, p. 5); `0.51%` on KITTI `00–10` (Table III, p. 5); `33.33` on HILTI `Exp07` (Table IV, p. 6); `0.24 m` / `0.20 m` APE RMSE on Ground-Challenge `Corridor1`/`Corridor2` (Table V, p. 6); `1.99 m` APE RMSE and `0.09 m` RPE RMSE on SubT-MRS `Long Corridor` (Table VI, p. 6).
- **Author-Stated Limitation:** GenZ-ICP is LiDAR-only; the authors state that future work must integrate it into a LiDAR-inertial framework to handle aggressive motion (Section V, p. 8).

### 3.2 Point-LIO [2]
- **Problem Addressed:** Frame-based LIO systems (e.g., FAST-LIO2) are limited to 10–20 Hz scan-rate output and diverge during severe vibrations or aggressive rotations when the IMU saturates.
- **Method (5 Steps):** (1) Ingest each raw LiDAR point at its individual sampling timestamp alongside synchronized IMU readings; (2) propagate a manifold error-state kinematic model augmented with true angular velocity $\boldsymbol{\omega}$ and linear acceleration $\mathbf{a}$ driven by stochastic random walks ($\dot{\boldsymbol{\omega}}=\mathbf{w}_\omega$, $\dot{\mathbf{a}}=\mathbf{w}_a$); (3) treat raw IMU measurements as observation outputs ($\tilde{\boldsymbol{\omega}} = \boldsymbol{\omega} + \mathbf{b}_g + \mathbf{n}_g$) rather than deterministic inputs, rejecting saturated channels; (4) perform point-by-point iEKF updates against local planar patches in an `ikd-Tree`; (5) output high-bandwidth odometry at 4–8 kHz and incrementally update the map.
- **Sensors & Datasets:** 3D LiDAR (Livox Avia/Mid-40/Mid-70, Velodyne, Ouster, Unitree L1/L2) + hardware-synchronized IMU. Evaluated on UrbanLoco (`ulhk_4–6`), NTU VIRAL, and custom aggressive-motion datasets (`racing_drone`, `PULSAR`, 75 rad/s pendulum).
- **Metrics:** ATE RMSE [m] and odometry output frequency [kHz].
- **Main Results:** `2.17 m` ATE RMSE on UrbanLoco `ulhk_4` vs. `2.57 m` for FAST-LIO2 (Table 5); stable tracking up to `75 rad/s` under IMU saturation; `4–8 kHz` output bandwidth.
- **Limitations:** Vulnerable to geometric degeneracy in featureless corridors, sensitive to dynamic objects and extrinsic/time-sync errors, and incurs higher CPU/memory load from point-wise `ikd-Tree` updates.

---

## 4. Experimental Setup

- **Hardware:** HP EliteBook x360 1030 G4, Intel Core i7-8665U (4 cores / 8 threads @ 1.90 GHz), 15 GiB RAM, Intel UHD Graphics 620.
- **OS & Container:** Fedora 44 Workstation host running an isolated Podman container (`genz-icp-ros2:humble`) based on `docker.io/osrf/ros:humble-desktop` (Ubuntu 22.04.5 LTS, ROS 2 Humble, `g++ 11.4.0`, `cmake 3.22.1`, `evo 1.38.0`, `rosbags 0.11.11`).
- **Repository & Commit:** `https://github.com/cocel-postech/genz-icp` pinned at `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`.
- **Dataset & Sequence:** KITTI Odometry `Seq. 04` (`2011_09_30_drive_0016_sync`, 279 Velodyne HDL-64E scans, 28.94 s, ~394 m; official ground truth `04.txt` has 271 poses for frames `000000–000270`). Raw `.bin` scans and `timestamps.txt` were packaged into a ROS 2 `.db3` bag on `/velodyne_points` (`frame_id: velodyne`).
- **Configuration (`config/experiment.yaml` / `kitti.yaml`):** `deskew: false`, `min_range: 5.0`, `max_range: 100.0`, `voxel_size: 0.6`, `desired_num_voxelized_points: 3000`, `planarity_threshold: 0.18`, `max_points_per_voxel: 3`, `initial_threshold: 2.0`, `min_motion_th: 0.1`, `max_num_iterations: 100`.
- **Problems & Solutions:**
  1. *SharePoint throttling:* `00.zip` (7.0 GB) throttled at ~146 KB/s; switched to KITTI `Seq. 04` (1.05 GiB on AWS S3), the smallest complete KITTI Odometry sequence.
  2. *Real-time frame drops:* At `--rate 1.0`, `KeepLast(1)` QoS dropped 229/279 scans on the 4-core laptop CPU (~0.5 s/scan); reduced playback to `--rate 0.2`, yielding 275/279 processed scans.
  3. *SciPy / NumPy ABI mismatch:* Upgraded `scipy` to `1.15.3` inside the container to match `numpy 2.2.6` for `evo`.

---

## 5. Results

GenZ-ICP processed **275** scans and recorded `/genz/odometry` and `/genz/trajectory`. Ground-truth poses (`04.txt`, in `cam0`) were transformed into the `velodyne` frame using `calib_velo_to_cam.txt` and exported to TUM format alongside the estimated trajectory (`results/trajectories/`). Evaluation was performed with `evo_ape` and `evo_rpe` using SE(3) Umeyama alignment (`-a`).

| Metric | Interval / Alignment | RMSE [m] | Mean [m] | Median [m] | Std [m] | Min [m] | Max [m] |
|---|---|---|---|---|---|---|---|
| **ATE** (`evo_ape tum -a`) | Full trajectory (SE(3) aligned) | **0.3665** | 0.3111 | 0.2603 | 0.1938 | 0.1036 | 1.7455 |
| **RPE** (`evo_rpe tum -a`) | `10.0 m` distance interval | **0.2538** | 0.1431 | 0.1089 | 0.2096 | 0.0283 | 1.3340 |
| **RPE** (`evo_rpe tum -a`) | `10 frames` (~1.0 s) interval | **0.3017** | 0.1867 | 0.1424 | 0.2369 | 0.0216 | 1.3285 |

The generated plots are stored under `results/plots/`:

![2D Trajectory Comparison](../../results/plots/trajectory_2d_kitti_04.png)
*Fig. 1. Top-down XY trajectory of GenZ-ICP (SE(3) aligned) vs. KITTI Seq. 04 ground truth.*

![ATE Over Time](../../results/plots/ape_kitti_04.png)
*Fig. 2. Absolute Trajectory Error (ATE) over time on KITTI Seq. 04 (RMSE = 0.3665 m).*

![RPE 10m Over Time](../../results/plots/rpe_10m_kitti_04.png)
*Fig. 3. Relative Pose Error (RPE) over 10 m intervals on KITTI Seq. 04 (RMSE = 0.2538 m).*

- Additional plots: `trajectory_xy_z_kitti_04.png` (XY + Z elevation profile) and `rpe_10f_kitti_04.png` (10-frame RPE).

---

## 6. Discussion

### 6.1 Comparison with the GenZ-ICP Paper
Our measured ATE RMSE of `0.3665 m` over ~394 m (~0.093% of total path length) confirms that GenZ-ICP tracks KITTI `Seq. 04` accurately with minimal drift. The paper reports `0.51%` relative translational error averaged across all 11 KITTI sequences (`00–10`) using the KITTI 100–800 m devkit metric (Table III, p. 5). Differences arise because `Seq. 04` is a short, straight road without loop-heavy urban turns, `evo` measures frame-level ATE and 10 m / 10-frame RPE, and 4 of 279 scans were still skipped at `--rate 0.2` (plus `279` raw scans vs. `271` GT poses causing a `1.7455 m` initial alignment spike at $t=0$).

### 6.2 Comparison of GenZ-ICP and Point-LIO
| Dimension | GenZ-ICP (Paper 2) | Point-LIO (Paper 5) |
|---|---|---|
| **Sensors** | 3D LiDAR only | 3D LiDAR + hardware-synchronized 6/9-axis IMU |
| **Dataset** | Newer College, MulRan, KITTI (`00–10`), HILTI (`Exp07`), Ground-Challenge, SubT-MRS; **Our run:** KITTI `Seq. 04` | UrbanLoco (`ulhk_4–6`), NTU VIRAL, custom aggressive-motion rigs (`racing_drone`, `PULSAR`, `75 rad/s`) |
| **Error** | **Paper:** KITTI `0.51%` rel. trans. err; SubT-MRS `1.99 m` ATE RMSE.<br>**Ours (KITTI `04`):** `0.3665 m` ATE RMSE, `0.2538 m` RPE (10 m) RMSE | **Paper:** UrbanLoco `ulhk_4` `2.17 m` ATE RMSE (vs. FAST-LIO2 `2.57 m`, Table 5) *(not replicated)* |
| **Runtime** | Scan-rate (10 Hz native; ~0.5 s/scan on i7-8665U at `desired_num_voxelized_points=3000`) | High-bandwidth point-wise odometry output at **4–8 kHz** |
| **Hardware** | **Paper:** Workstation CPU. **Ours:** Intel i7-8665U (4C/8T), 15 GiB RAM | **Paper:** Onboard UAV/workstation CPUs + Livox Avia/built-in IMU (ROS 1) |
| **Failure Cases** | Sudden aggressive rotations (no IMU prior); long-loop drift without loop closure | Featureless long corridors (geometric degeneracy); missing per-point `time` field or sync/extrinsic errors |

GenZ-ICP is preferable in structured/degenerated environments (tunnels, corridors) and when IMU calibration is unavailable, whereas Point-LIO is preferable for agile aerial platforms experiencing severe vibration, rapid rotation, or IMU saturation. Neither algorithm is universally superior.

---

## 7. Conclusion

We analyzed GenZ-ICP and Point-LIO, verified their dataset compatibility, and successfully replicated GenZ-ICP in ROS 2 Humble on KITTI Odometry `Seq. 04`. GenZ-ICP achieved **0.3665 m ATE RMSE** and **0.2538 m RPE RMSE (10 m)**, demonstrating accurate, low-drift LiDAR-only odometry in an urban road environment without inertial fusion.

---

## References

[1] D. Lee, H. Lim, and S. Han, "GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting," *IEEE Robot. Autom. Lett.*, vol. 10, no. 1, pp. 152–159, Jan. 2025, doi: 10.1109/LRA.2024.3498779.  
[2] D. He, W. Xu, N. Chen, F. Kong, C. Yuan, and F. Zhang, "Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry," *Adv. Intell. Syst.*, vol. 5, no. 7, art. 2200459, Jul. 2023, doi: 10.1002/aisy.202200459.  
[3] A. Geiger, P. Lenz, C. Stiller, and R. Urtasun, "Vision meets robotics: The KITTI dataset," *Int. J. Robot. Res.*, vol. 32, no. 11, pp. 1231–1237, 2013.  
[4] M. Grupp, "evo: Python package for the evaluation of odometry and SLAM," GitHub repository, https://github.com/MichaelGrupp/evo.

