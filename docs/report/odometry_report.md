Odometry assignment, report version 2

# Odometry from Papers to Real Data

**Student Name:** Zeamanuel Mebit  
**Student ID:** UGR/9677/16  
**Date:** December 26, 2026  
**Combination:** Combination 9 — LiDAR Group  
**Paper 1 (Assignment Paper 2):** *GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting* (Daehan Lee et al., *IEEE RA-L*, Jan. 2025)  
**Paper 2 (Assignment Paper 6):** *FAST-LIVO2: Fast, Direct LiDAR–Inertial–Visual Odometry* (Chunran Zheng et al., *IEEE T-RO*, 2025)  
**Bonus Parts:** Part 5 (collaborative handheld camera, Appendix A) and Part 6 (voxel-size sensitivity, Appendix B)

---

## Abstract

This report investigates and compares two modern odometry frameworks from Combination 9—**GenZ-ICP** (LiDAR-only) and **FAST-LIVO2** (LiDAR-inertial-visual)—and presents a reproducible ROS 2 replication of GenZ-ICP on real benchmark data. Although both papers share Hilti'22 `Exp07 Long Corridor`, its public ground truth (`exp07_long_corridor.txt`) contains only six sparse 3-DoF Total Station positions, which cannot support dense RPE or continuous trajectory plots. Therefore, GenZ-ICP (`cocel-postech/genz-icp`, commit `ba0e648f`) was replicated inside an isolated Ubuntu 22.04 / ROS 2 Humble container on **KITTI Odometry `Seq. 04`** (`2011_09_30_drive_0016_sync`, ~394 m straight urban road). Using an audited evaluation of **263** exact-timestamp-matched poses against dense 6-DoF KITTI ground truth transformed to the `velodyne` frame (`evo`, SE(3) Umeyama alignment), GenZ-ICP achieved an **ATE RMSE of 0.3679 m** (mean `0.3130 m`, median `0.2639 m`), a **10 m RPE RMSE of 0.2540 m**, and a **10-frame (~1.0 s) RPE RMSE of 0.3045 m**.

---

## 1. Introduction

Odometry estimates a robot's 6-DoF pose ($R \in SO(3)$, $t \in \mathbb{R}^3$) over time from onboard sensors without global loop closure. In GPS-denied environments, 3D LiDAR and camera-based odometry are foundational for autonomous navigation and mapping.

This project examines **Combination 9 (LiDAR group)**:
1. **GenZ-ICP** [1], a LiDAR-only scan-to-map ICP method that adaptively weights point-to-plane and point-to-point residuals to generalize across structured/unstructured scenes and resist one-directional corridor degeneracy.
2. **FAST-LIVO2** [2], a fast, direct LiDAR-inertial-visual odometry system that sequentially fuses LiDAR point-to-plane updates and sparse direct image-patch alignment inside an Error-State Iterated Kalman Filter (ESIKF) on a unified voxel map.

We cover odometry fundamentals (Section 2), structured analyses of both papers (Section 3), our containerized ROS 2 replication of GenZ-ICP on KITTI `Seq. 04` (Sections 4–5), a comparative discussion (Section 6), a collaborative Part 5 handheld camera–IMU experiment (Appendix A), and an individual voxel-size sensitivity study (Appendix B).

---

## 2. Background

### 2.1 Visual Odometry (VO)
Visual odometry estimates camera ego-motion from sequential images (monocular, stereo, or RGB-D). In **feature-based VO**, salient keypoints (e.g., ORB, Shi-Tomasi) are detected and tracked via optical flow or descriptor matching with RANSAC outlier rejection; in **direct VO**, poses are optimized by minimizing photometric intensity residuals across high-gradient pixels. Motion estimation recovers relative pose $\Delta T_{k-1,k} \in SE(3)$ from epipolar geometry (Essential matrix $E = [t]_\times R$ for 2D–2D pairs) or Perspective-n-Point (PnP minimizing 3D–2D reprojection error), and global pose is accumulated via $T_k = T_{k-1}\Delta T_{k-1,k}$. Because monocular cameras lack metric depth, pure monocular VO suffers from scale ambiguity and scale drift, alongside drift from pixel noise, rolling-shutter distortion, and inaccurate triangulation. Pure VO uses only images; fusing an IMU (forming **VIO**) provides high-rate angular velocity and linear acceleration that constrain rotation, recover metric scale, and bridge brief visual dropouts. A classic VO failure case is a **glass-walled corridor**, where glass transparency (exposing distant background features behind the walls), specular reflections (producing mirrored or ghost features of lights, walls, or the platform itself), and low-texture glare regions vary with viewing angle and lighting. These misleading and inconsistent visual features cause unreliable keypoint detection, false descriptor matching, and corrupted tracking that violate static-scene assumptions, leading to incorrect relative motion estimates and rapid pose drift.

### 2.2 LiDAR Odometry (LO)
LiDAR odometry estimates ego-motion directly in metric scale by aligning sequential 3D point clouds (10–20 Hz). Raw scans are voxel-downsampled, range-filtered, and—when needed—deskewed, then registered against a previous scan or local submap via Iterative Closest Point (ICP). Point-to-point ICP minimizes $\|Rp + t - q\|^2$, whereas point-to-plane ICP minimizes $((Rp + t - q)\cdot n)^2$ along estimated surface normals $n$, solved iteratively via Gauss-Newton linearization on $SE(3)$ and accumulated via $T_k = T_{k-1}\Delta T_{k-1,k}$. Drift accumulates from sparse distant returns, noisy normal estimation in unstructured vegetation, dynamic objects, and finite voxel resolution. Pure LO uses only LiDAR scans; fusing an IMU (forming **LIO**) supplies high-frequency motion priors for intra-scan deskewing and fast rotations. A classic LO failure case is a **glass-walled corridor**, where laser beams interact unpredictably with glass depending on incidence angle, surface coating, and cleanliness: pulses may transmit through the glass to return background objects, reflect specularly to create phantom or multi-path returns, or drop out entirely as weak/missing measurements. These missing, weak, and misleading geometric returns corrupt local surface normals and scan-to-map correspondences, while a straight corridor's lack of longitudinal geometric constraints leaves point-to-plane registration ill-conditioned—producing biased motion estimates and severe axial or rotational drift.

---

## 3. The Two Papers

### 3.1 GenZ-ICP [1]
- **Bibliographic Verification:** Published in *IEEE Robotics and Automation Letters* (RA-L), Vol. 10, No. 1, pp. 152–159, **Jan. 2025**, DOI: `10.1109/LRA.2024.3498779` (`arXiv:2411.06766v1`). Although accepted Oct. 31, 2024 (Crossref created Nov. 14, 2024; hence referenced as 2024 in the assignment), the formal journal issue is Jan. 2025.
- **Problem Addressed:** Single-metric ICP fails to generalize: point-to-point lacks accuracy in structured scenes, whereas point-to-plane degrades in noisy unstructured environments and diverges in geometrically degenerate corridors.
- **Method (5 Steps, Section III, pp. 2–5):**
  - **S1:** Transform the current scan into the map frame using a constant-velocity prior and find scan-to-map correspondences.
  - **S2:** Classify each correspondence as planar or non-planar using neighbor count ($\tau_{\text{num}}$) and PCA surface variation $\frac{\lambda_3}{\lambda_1+\lambda_2+\lambda_3} < \tau_{\text{planar}}$ (Eq. 3).
  - **S3:** Assign linearized point-to-plane residuals $e_{\text{pl}}$ to planar pairs ($N_{\text{pl}}$) and point-to-point residuals $e_{\text{po}}$ to non-planar pairs ($N_{\text{po}}$).
  - **S4:** Compute adaptive weight $\alpha = \frac{N_{\text{pl}}}{N_{\text{pl}}+N_{\text{po}}}$ and minimize $\alpha \sum \|e_{\text{pl}}\|^2 + (1-\alpha)\sum \|e_{\text{po}}\|^2$ (Eqs. 2, 14).
  - **S5:** Solve the well-conditioned $6 \times 6$ linear least-squares system iteratively and update the local map.
- **Sensors & Datasets:** 3D LiDAR only (Ouster OS1-64, Velodyne HDL-64E/VLP-16, Hesai PandarXT-32). Evaluated on Newer College (`short`, `long`), MulRan (`KAIST`, `DCC`, `Riverside`, `Sejong`), KITTI (`00–10`), HILTI-Oxford (`Exp07`), Ground-Challenge (`Corridor1/2`), and SubT-MRS (`Long_Corridor`).
- **Metrics:** Relative Translational Error (%) (Tables I–III, p. 5); APE [m] and RPE [m] via `evo` (Tables V–VI, p. 6); HILTI Score (Table IV, p. 6); translational Hessian condition number (Fig. 5, p. 7).
- **Main Results:** Newer College `short`/`long`: `0.46%` / `0.94%` (Table I, p. 5); MulRan `KAIST`/`Sejong`: `2.27%` / `4.62%` (Table II, p. 5); KITTI `00–10`: `0.51%` (Table III, p. 5); HILTI `Exp07`: `33.33` (Table IV, p. 6); Ground-Challenge `Corridor1`/`2`: `0.24 m` / `0.20 m` APE RMSE (Table V, p. 6); SubT-MRS `Long Corridor`: `1.99 m` APE RMSE, `0.09 m` RPE RMSE (Table VI, p. 6).
- **Author-Stated Limitation (Section V, p. 8):** GenZ-ICP is LiDAR-only; the authors explicitly note that future work is needed to integrate it into a LiDAR-inertial framework to improve robustness against aggressive motion.
- **Read in full:** yes

### 3.2 FAST-LIVO2 [2]
- **Bibliographic Verification:** Published in *IEEE Transactions on Robotics* (T-RO), Vol. 41, pp. 326–346, **2025**, DOI: `10.1109/TRO.2024.3502198` (`arXiv:2408.14035v2`, Aug. 2024). Accepted Oct. 2024 (Crossref created Nov. 19, 2024; hence referenced as 2024 in the assignment), with formal journal issue year 2025.
- **Problem Addressed:** Single-sensor SLAM fails in structureless or textureless scenes, while existing LIVO systems rely on slow feature extraction or dense pixel rendering (R3LIVE) and suffer from LiDAR/camera measurement dimension mismatch, illumination shifts, and LiDAR blind zones.
- **Method (5 Steps, Sections IV–VII, Algorithm 1, pp. 5–10):**
  - **S1 (Scan Recombination):** Segment asynchronous LiDAR points (100–500 kHz) to match camera frame timestamps $t_k$ (e.g., 10 Hz).
  - **S2 (IMU Propagation):** Forward-propagate the 19-DoF manifold state (including inverse exposure time $\tau$) and backward-propagate to deskew LiDAR points to $t_k$.
  - **S3 (Sequential ESIKF — LiDAR Update):** Register raw downsampled LiDAR points against voxel-map plane priors (point-to-plane) to update state and covariance.
  - **S4 (Sequential ESIKF — Sparse Direct Visual Update):** Query visible voxel map points (using on-demand raycasting in LiDAR blind zones), warp reference patches using LiDAR plane priors, and minimize direct photometric error across a 3-level pyramid while estimating $\tau$ online.
  - **S5 (Unified Map & Patch Update):** Update voxel geometry and dynamically attach/refine high-parallax reference patches in a parallel normal-refinement thread.
- **Sensors & Datasets:** 3D LiDAR (Livox Avia, Hesai PandarXT-32, Ouster OS1-128) + synchronized global-shutter RGB camera + 6-axis IMU. Evaluated on 25 public sequences (Hilti'22, Hilti'23, NTU VIRAL) and private handheld/UAV datasets.
- **Metrics:** ATE RMSE [m] (Table II, p. 13) and per-frame runtime [ms] on Intel i7-10700K and ARM (Table III, p. 17).
- **Main Results:** `0.044 m` average ATE RMSE across all 25 public sequences (vs. FAST-LIO2 `0.308 m`, R3LIVE `0.453 m`, Table II, p. 13); Hilti'22 `Exp11` (`Lower Gallery`) / `Exp07` (`Long Corridor`): `0.024 m` / `0.067 m`; NTU VIRAL `eee_01` / `nya_01` / `sbs_01`: `0.068 m` / `0.043 m` / `0.087 m`; average runtime `30.03 ms/frame` on i7-10700K (`17.13 ms` LiDAR + `12.90 ms` image) and `78.44 ms/frame` on ARM (Table III, p. 17).
- **Author-Stated Limitation (Section XI, p. 19):** *"As an odometry, FAST-LIVO2 may have drifts over long distances. In the future, we could integrate loop closure and the sliding window optimization into FAST-LIVO2 to mitigate this long-term drift."*
- **Read in full:** yes

---

## 4. Experimental Setup

- **Host & Container:** HP EliteBook x360 1030 G4, Intel Core i7-8665U (4 cores / 8 threads @ 1.90 GHz), 15 GiB RAM, Intel UHD Graphics 620, running Fedora 44 Workstation. To match ROS 2 Humble's Ubuntu 22.04 target without modifying the host OS, all builds and runs execute inside a Podman container (`genz-icp-ros2:humble`, Ubuntu 22.04.5 LTS, ROS 2 Humble, `g++ 11.4.0`, `cmake 3.22.1`, `evo 1.38.0`, `rosbags 0.11.11`, `scipy 1.15.3`).
- **Implementation:** Official `cocel-postech/genz-icp` repository (`src/genz-icp`, commit `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`, latest commit date `2026.12.10`), built unmodified with `colcon build --packages-select genz_icp --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install`.
- **Dataset & Sequence:** KITTI Odometry `Seq. 04` (`2011_09_30_drive_0016_sync`, ~394 m straight urban road). Raw Velodyne HDL-64E `.bin` scans (279 frames `000000–000278`, `28.941 s`) and `timestamps.txt` were converted to a ROS 2 `.db3` bag on `/velodyne_points` (`frame_id: velodyne`). Official KITTI Odometry ground truth (`04.txt`) provides 271 poses (`000000–000270`) in `cam0` coordinates.
- **Parameters (`config/experiment.yaml` / `kitti.yaml`):** Non-default values from `odometry.launch.py` defaults: `min_range: 5.0` (default `0.3`), `voxel_size: 0.6` (default `0.3`), `desired_num_voxelized_points: 3000` (default `2000`), `planarity_threshold: 0.18` (default `0.2`), `max_points_per_voxel: 3` (default `1`). All other parameters (`deskew: false`, `max_range: 100.0`, `initial_threshold: 2.0`, `min_motion_th: 0.1`, `max_num_iterations: 100`, `convergence_criterion: 0.0001`) match defaults.
- **Verified Baseline Run (`kitti_04_baseline_r0p2`):** Executed via `scripts/run_odometry.sh --rate 0.2 --run-id kitti_04_baseline_r0p2` with deterministic `/odometry_node` + `ros2 bag record` subscription handshakes and live RViz2 (`rviz/odometry.rviz`, `Fixed Frame: odom`, `Target Frame: velodyne`). At `0.2x` playback (`~0.5 s`/scan vs. the `10 Hz` nominal Velodyne scan rate), the run took `~148.6 s` wall-clock time for the `28.94 s` bag.
- **Problems, Diagnosis, Workarounds & Unresolved Limitations:**
  - *Dataset acquisition:* SharePoint throttling (~146 KB/s) on the 7.0 GB `00.zip` archive was resolved by selecting KITTI `Seq. 04` (1.05 GiB on AWS S3).
  - *Container dependency mismatch:* `scipy`/`numpy 2.2.6` ABI incompatibility in `evo` was resolved by upgrading `scipy` to `1.15.3`.
  - *Missing scans & real-time bottleneck (unresolved):* **(a) Symptoms:** Out of `279` input scans (`000000–000278`), `odometry_node` published `271` poses (`000002–000278`); `8` scans were missing (`000000–000001` at startup and `[150, 159, 189, 206, 218, 228]` mid-run), leaving `263` valid matched pairs against the `271`-pose GT (`000000–000270`). **(b) Diagnosis:** *Confirmed:* `OdometryServer.cpp` uses `KeepLast(1)` QoS, so scans arriving before the previous registration finishes are overwritten; on our 4-core i7-8665U, `1.0x`/`0.5x` playback overwhelmed CPU capacity (`0.5x` captured only `198` poses), and even at `0.2x` (`~0.5 s`/scan), transient CPU/RViz2 spikes caused `6` mid-run drops. *Plausible:* Frames `000000–000001` were missed despite subscription polling, likely due to Fast-DDS publisher-startup discovery latency (per-packet DDS traces were not logged). **(c) Attempts/Workarounds:** Added `/odometry_node` and `ros2 bag record` subscription polling in `run_odometry.sh`, reduced playback to `0.2x` (`198` $\to$ `271` poses; ATE RMSE `0.7704 m` $\to$ `0.3679 m`), and audited `evo` over the `263` exact-timestamp pairs (`docs/trajectory_association_audit.md`). **(d) Remaining limitation:** Real-time `10 Hz` (`1.0x`) execution was **not** achieved on this hardware, and the `8` missing scans (`000000–000001` and the `6` mid-run frames) were **not** recovered.

---

## 5. Results

In `kitti_04_baseline_r0p2`, `271` `/genz/odometry` and `271` `/genz/trajectory` messages were recorded (frames `000002–000278`). An independent trajectory-association audit (`docs/trajectory_association_audit.md`) verified that **8** estimated poses (`000271–000278`) lie beyond official GT (`000000–000270`) and **8** GT poses (`[0, 1, 150, 159, 189, 206, 218, 228]`) had no matching scan, leaving **exactly `263` valid 1:1 timestamp-matched pairs** (`max_dt = 0.000000000 s`). Ground-truth poses $T^{C_0}_{C_k}$ were transformed from `cam0` to `velodyne` via $T^{V_0}_{V_k} = T_{\text{cam\_velo}}^{-1} \, T^{C_0}_{C_k} \, T_{\text{cam\_velo}}$ (`calib_velo_to_cam.txt`) and aligned with `evo` SE(3) Umeyama alignment (`-a --t_max_diff 0.001`).

| Metric | Alignment / Interval | RMSE [m] | Mean [m] | Median [m] | Std [m] | Min [m] | Max [m] |
|---|---|---|---|---|---|---|---|
| **ATE** (`evo_ape tum -a`) | Full trajectory (`263` pairs) | **0.3679** | 0.3130 | 0.2639 | 0.1933 | 0.1058 | 1.7455 |
| **RPE** (`evo_rpe tum -a`) | `10.0 m` distance interval | **0.2540** | 0.1437 | 0.1029 | 0.2094 | 0.0283 | 1.3340 |
| **RPE** (`evo_rpe tum -a`) | `10 frames` (~1.0 s) interval | **0.3045** | 0.1915 | 0.1517 | 0.2367 | 0.0216 | 1.3285 |

![2D Trajectory Comparison](../../results/runs/kitti_04_baseline_r0p2/plots/trajectory_2d_valid263_kitti_04_baseline_r0p2.png)
*Fig. 1. Top-down XY trajectory of GenZ-ICP (SE(3) aligned, 263 valid pairs) vs. KITTI Seq. 04 ground truth.*

![ATE Over Time](../../results/runs/kitti_04_baseline_r0p2/plots/ape_kitti_04_baseline_r0p2.png)
*Fig. 2. Absolute Trajectory Error (ATE) over time on `kitti_04_baseline_r0p2` (RMSE = 0.3679 m).*

![RPE 10m Over Time](../../results/runs/kitti_04_baseline_r0p2/plots/rpe_10m_kitti_04_baseline_r0p2.png)
*Fig. 3. Relative Pose Error (RPE, 10 m interval) on `kitti_04_baseline_r0p2` (RMSE = 0.2540 m).*

---

## 6. Discussion

### 6.1 Comparison with the GenZ-ICP Paper
GenZ-ICP reports `0.51%` relative translational error averaged across KITTI `Seq. 00–10` using the KITTI 100–800 m devkit metric (Table III, p. 5). Our `kitti_04_baseline_r0p2` run achieved `0.3679 m` ATE RMSE over ~394 m (`~0.093%` of path length) and `0.2540 m` RPE (10 m). Differences arise because `Seq. 04` is a single straight urban road (without multi-kilometer loops), `evo` evaluates frame-level SE(3)-aligned ATE/RPE rather than KITTI devkit segments, and 8 GT frames were unmatched (including `000000–000001`, causing the `1.7455 m` initial alignment spike in Fig. 2).

### 6.2 Comparison of GenZ-ICP and FAST-LIVO2
| Dimension | GenZ-ICP (Paper 2) | FAST-LIVO2 (Paper 6) |
|---|---|---|
| **Sensors** | 3D LiDAR only | 3D LiDAR + global-shutter RGB camera + 6-axis IMU |
| **Datasets** | Newer College, MulRan, KITTI (`00–10`), **Hilti'22 (`Exp07`)**, Ground-Challenge, SubT-MRS; **Ours:** KITTI `04` | **Hilti'22 (`Exp07 Long Corridor`, etc.)**, Hilti'23, NTU VIRAL (25 public sequences) + private handheld/UAV |
| **Core Algorithm** | Adaptive point-to-plane + point-to-point ICP | Sequential ESIKF (LiDAR point-to-plane + sparse direct image patch alignment) on unified voxel map |
| **Accuracy** | **Paper:** KITTI `00–10` `0.51%`; **Hilti `Exp07` HILTI Score: `33.33`** (Table IV, p. 6); SubT-MRS `1.99 m` ATE.<br>**Ours (`04`):** `0.3679 m` ATE, `0.2540 m` RPE (10 m) | **Paper (Table II, p. 13):** **`0.067 m` ATE RMSE on Hilti'22 `Long Corridor` (`Exp07`)**; `0.044 m` avg ATE RMSE across 25 sequences *(not replicated)* |
| **Runtime** | **Paper:** Scan-rate (10 Hz); **Ours:** Not real-time on i7-8665U (`~0.5 s`/scan capacity at `0.2x` playback; drops scans at `1.0x`) | `30.03 ms/frame` on i7-10700K; `78.44 ms` on ARM (Table III, p. 17) |
| **Hardware** | **Paper:** Workstation CPU. **Ours:** i7-8665U (4C/8T), 15 GiB RAM (Podman + RViz2) | i7-10700K desktop & ARM onboard UAV (Livox Avia + camera + IMU) |
| **Parameters a user must tune** | **12** exposed algorithmic/range/solver parameters (`odometry.launch.py` / `OdometryServer.cpp`; `11` in `kitti.yaml`) | **38** exposed algorithmic/mode/noise parameters (`avia.yaml` + `scale` in `camera_pinhole.yaml`) |
| **Failure Cases** | Aggressive rotations (no IMU); glass-walled corridors; long-loop drift | Dual visual-LiDAR degeneracy; glass-walled corridors; severe glare/darkness; extrinsic/sync error |
| **Limitations** | LiDAR-only (Sec. V, p. 8); no loop closure | Long-distance drift without loop closure/sliding window (Sec. XI, p. 19); strict calibration |

*Parameter-Counting Methodology:* A parameter is counted only if it is an exposed configuration setting that a user may reasonably adjust to adapt the algorithm to a dataset, sensor, environment, or operating condition. Consistently excluded for both methods are: ROS topic/frame names, driver-workaround or visualization/logging flags, output paths/file-saving options, fixed dataset-specific physical calibration values (extrinsics and camera intrinsics/dimensions), internal hardcoded constants, and duplicates across files. These counts are configuration-based estimates under this rule, not universal measures of algorithm complexity. Applying this rule to **GenZ-ICP** (`OdometryServer.cpp`, `odometry.launch.py`, `kitti.yaml`) yields **12** parameters (`deskew`, `min_range`, `max_range`, `voxel_size`, `map_cleanup_radius`, `desired_num_voxelized_points`, `planarity_threshold`, `max_points_per_voxel`, `max_num_iterations`, `convergence_criterion`, `initial_threshold`, `min_motion_th`; excluding `base_frame`, `odom_frame`, `publish_odom_tf`, `visualize`, `config_file`). Applying the same rule to **FAST-LIVO2** (`hku-mars/FAST-LIVO2`, `avia.yaml` + `camera_pinhole.yaml`) yields **38** parameters across `common` mode switches (`img_en`, `lidar_en`: 2), `time_offset` (`exposure_time_init`: 1), `preprocess` (5), `vio` (10), `imu` (6), `lio` (8), `local_map` (`map_sliding_en`, `half_map_size`, `sliding_thresh`: 3), `uav` (`imu_rate_odom`, `gravity_align_en`: 2), and `camera_pinhole.yaml` (`scale`: 1)—excluding ROS topics/bug-fix flags, `publish`/`pcd_save`, fixed `extrin_calib` (`extrinsic_T/R`, `Rcl`, `Pcl`), fixed `imu/img_time_offset`, and fixed camera intrinsics/dimensions.

Both papers evaluate on **Hilti'22 `Exp07` (`Long Corridor`)**: in the paper-reported results, FAST-LIVO2 reports **`0.067 m` ATE RMSE** (Table II, p. 13, via the Hilti evaluation server using LiDAR + camera + IMU), while GenZ-ICP reports a **HILTI Score of `33.33`** (Table IV, p. 6, using LiDAR only, outperforming KISS-ICP's `0.00` and DLO's `13.33`). Because `0.067 m` ATE RMSE and a `33.33` HILTI Score are fundamentally different metrics—and come from different sensor suites and evaluation protocols—they cannot be compared numerically to declare one method more accurate. Similarly, FAST-LIVO2's `30.03 ms/frame` runtime was measured on an 8-core i7-10700K desktop, whereas our GenZ-ICP replication ran on a 4-core i7-8665U laptop inside Podman with RViz2, where `10 Hz` real-time execution was not achieved (`~0.5 s`/scan at `0.2x` playback). In our own replication on KITTI `Seq. 04`, GenZ-ICP achieved `0.3679 m` ATE RMSE and `0.2540 m` RPE RMSE (10 m) using LiDAR only (FAST-LIVO2 was not replicated). Across their respective operating regimes, GenZ-ICP excels in zero-calibration LiDAR-only deployments and dark or textureless environments, whereas FAST-LIVO2 excels in agile multi-sensor navigation where hardware time synchronization and LiDAR–IMU–camera extrinsic calibration are available.

---

## 7. Conclusion

We analyzed GenZ-ICP and FAST-LIVO2, verified dataset and calibration consistency, and replicated GenZ-ICP in ROS 2 Humble on KITTI `Seq. 04`. Over 263 verified pose pairs, GenZ-ICP achieved **0.3679 m ATE RMSE** and **0.2540 m RPE RMSE (10 m)**, confirming accurate LiDAR-only odometry alongside clear trade-offs between voxel resolution, CPU throughput, and multi-sensor fusion.

---

## References

[1] D. Lee, H. Lim, and S. Han, "GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting," *IEEE Robot. Autom. Lett.*, vol. 10, no. 1, pp. 152–159, Jan. 2025, doi: 10.1109/LRA.2024.3498779.  
[2] C. Zheng et al., "FAST-LIVO2: Fast, Direct LiDAR–Inertial–Visual Odometry," *IEEE Trans. Robot.*, vol. 41, pp. 326–346, 2025, doi: 10.1109/TRO.2024.3502198.  
[3] A. Geiger, P. Lenz, C. Stiller, and R. Urtasun, "Vision meets robotics: The KITTI dataset," *Int. J. Robot. Res.*, vol. 32, no. 11, pp. 1231–1237, 2013.  
[4] M. Grupp, "evo: Python package for the evaluation of odometry and SLAM," https://github.com/MichaelGrupp/evo.

---

## Appendix A: Handheld Camera Experiment (Part 5 — Collaborative)

Although Combination 9 is a LiDAR-group assignment (so Part 5 is optional), we completed the handheld camera–IMU experiment collaboratively in a pair with **Efrata Melese** (`UGR/6776/16`, Combination 16). Because GenZ-ICP is LiDAR-only, Part 5 was executed using **OpenVINS** (monocular + IMU) in ROS 2 Jazzy. All code, configurations, estimated trajectories, and plots are hosted in our shared repository: `https://github.com/Efrata-Habte/Openvins-handheld`.

- **Data Acquisition & Setup:** We recorded an `85 s` closed-loop walk (`62.1 m`) along the first-floor corridor of the NB building using an **iPhone 11** and the `Spectacular Rec` app (`1920×1440` at `30 Hz` and `100 Hz` IMU), starting and returning to a marked `X` on the floor. The recording was converted to a ROS 2 bag with `640×480` images at `15 Hz` and `100 Hz` IMU.
- **Configuration & Calibration:** OpenVINS was configured for monocular-inertial operation (`use_stereo: false`, `max_cameras: 1`) with dynamic initialization enabled (`init_dyn_use: true`, `init_imu_thresh: 0.5`, `init_dyn_mle_max_time: 1.0 s`), `100 Hz` IMU rate, and consumer-grade IMU noise parameters (from the RealSense T265 config). We compared a `9×6` chessboard OpenCV calibration (`0.27 px` reprojection error, `fx = 548.6 px`) against the app-reported intrinsics (`fx = 497.2 px`); because low board tilt (~12°) left focal length and distortion poorly separated and 1 of 4 short chessboard-calibrated test runs lost tracking, we initialized from the app's values with online refinement enabled.
- **Results & Observations:** Across the `62.1 m` closed loop, OpenVINS achieved an end-point closure error of **`1.26 m`** (`2.0%` of path length; `1.25 m` horizontal, `0.08 m` vertical; `1.2–2.5 m` across 8 full runs). Gravity constrained roll and pitch and the accelerometer provided metric scale, while residual drift stemmed from the `2.4 s` moving initialization delay, absence of loop closure, shiny tiled floors with reflections, tight turns (up to ~80 deg/s), and zeroed camera–IMU extrinsics.

---

## Appendix B: Additional analysis: sensitivity study

### Voxel Size Sensitivity

Holding KITTI `Seq. 04`, `--rate 0.2`, and all other `kitti.yaml` parameters constant, we varied `voxel_size` (`0.3 m` and `1.0 m`) against the `0.6 m` baseline in isolated runs:

| Run ID | `voxel_size` [m] | Recorded Poses | Matched Pairs | ATE RMSE [m] | ATE Max [m] | RPE (10 m) RMSE [m] | RPE (10 f) RMSE [m] |
|---|---|---|---|---|---|---|---|
| `kitti_04_voxel0p3_r0p2` | `0.3` | `157` | `154` | `32.6249` | `98.0274` | `9.0124` | `14.7238` |
| **`kitti_04_baseline_r0p2`** | **`0.6`** | `271` | `263` | `0.3679` | `1.7455` | `0.2540` | `0.3045` |
| `kitti_04_voxel1p0_r0p2` | `1.0` | `267` | `260` | **`0.2961`** | **`0.9263`** | **`0.1209`** | **`0.1633`** |

![Part 6 Voxel Size Sensitivity](../../results/runs/kitti_04_voxel0p3_r0p2/plots/part6_voxel_comparison.png)
*Fig. B.1. Voxel-size sensitivity comparison on KITTI Seq. 04 (`0.2x` playback rate).*

**Interpretation:** Setting `voxel_size = 0.3 m` increased map density and per-scan CPU load on the i7-8665U beyond the `0.5 s` (`0.2x`) playback period, causing `KeepLast(1)` to drop ~44% of scans (`157` vs. `271`) and breaking the constant-velocity prior (`32.6249 m` ATE RMSE). Thus, the `0.3 m` degradation reflects a **CPU throughput bottleneck**, not an inherent geometric flaw of smaller voxels. In the controlled comparison (`0.6 m` vs. `1.0 m`, `263` vs. `260` matched pairs), `voxel_size = 1.0 m` reduced compute overhead and smoothed noisy roadside vegetation normals on this straight urban road, improving ATE RMSE from `0.3679 m` to `0.2961 m` and 10 m RPE RMSE from `0.2540 m` to `0.1209 m`.
