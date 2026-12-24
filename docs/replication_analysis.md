# Replication Analysis & Method Comparison (Part 4)

## 1. Comparison with the Original GenZ-ICP Paper

In the GenZ-ICP paper (Lee et al., *IEEE RA-L*, Jan. 2025, Table III, p. 5), the authors report an average **Relative Translational Error of 0.51%** across **KITTI Odometry `Seq. 00–10`** using the KITTI evaluation protocol (average drift over 100 m–800 m sub-sequences).

In our replication, we evaluated the official ROS 2 implementation (`cocel-postech/genz-icp`, commit `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`) on **KITTI Odometry `Seq. 04`** (`2011_09_30_drive_0016_sync`, 394 m straight urban road, 271 ground-truth frames) using `evo` (`evo_ape` and `evo_rpe` with SE(3) Umeyama alignment).

| Metric | Paper Result (GenZ-ICP, Table III / V–VI) | Our Result (KITTI `Seq. 04`) | Difference | Explanation |
|---|---|---|---|---|
| **KITTI Rel. Trans. Error (%)** | **0.51%** (mean over `Seq. 00–10`, Table III, p. 5) | *Not directly computed* (`ATE RMSE / 394 m ≈ 0.093%` global; `RPE 10 m mean = 1.43%`) | Different metric & single sequence | The paper reports KITTI devkit 100–800 m segment error across all 11 sequences (`00–10`); `Seq. 04` is a 394 m straight road without sharp turns, whereas `evo` measures frame-level ATE and 10 m / 10-frame RPE. |
| **ATE RMSE [m]** | Not reported for KITTI (reported on Ground-Challenge `0.20–0.24 m` & SubT-MRS `1.99 m`, Tables V–VI, p. 6) | **0.3665 m** (Mean: `0.3111 m`, Median: `0.2603 m`, Std: `0.1938 m`, Min: `0.1036 m`, Max: `1.7455 m`) | N/A (different dataset) | Low global drift on `Seq. 04`; the `1.75 m` max spike occurs at `t = 0` due to initial timestamp/frame association across 275 estimated vs. 271 GT poses. |
| **RPE RMSE (10 m) [m]** | Not reported for KITTI (`0.06–0.14 m` frame-to-frame on Ground-Challenge, Table V) | **0.2538 m** (Mean: `0.1431 m`, Median: `0.1089 m`, Std: `0.2096 m`, Max: `1.3340 m`) | Slightly higher local variance | `0.2x` bag playback on 4-core i7-8665U still dropped 4 of 279 scans (`275` poses recorded), creating occasional 2-step intervals in 10 m pairs. |
| **RPE RMSE (10 frames ≈ 1.0 s) [m]** | Not reported for KITTI | **0.3017 m** (Mean: `0.1867 m`, Median: `0.1424 m`, Std: `0.2369 m`, Max: `1.3285 m`) | N/A | Reflects ~1 s local relative motion error under `kitti.yaml` parameters (`voxel_size: 0.6`, `planarity_threshold: 0.18`). |

### Key Factors Explaining Differences
1. **Sequence Scope:** `Seq. 04` is a 28.9 s, 394 m straight urban road, whereas Table III averages over 11 sequences (`00–10`) including multi-kilometer loops (`Seq. 00`, `02`, `08`).
2. **Hardware & Playback Rate:** Running inside Podman on an Intel Core i7-8665U (1.90 GHz, 4C/8T) required `--rate 0.2` (2 Hz) because `odometry_node` uses `KeepLast(1)` QoS and drops scans when real-time 10 Hz playback exceeds CPU processing time (~0.5 s/scan). Even at `0.2x`, 275 of 279 scans were processed.
3. **Evaluation Toolkit:** We used `evo` (`evo_ape` / `evo_rpe` with SE(3) Umeyama alignment) in TUM format after transforming KITTI `04.txt` from `cam0` to `velodyne` using `calib_velo_to_cam.txt`.

---

## 2. Part 4 — Comparison of GenZ-ICP and Point-LIO

| Attribute | GenZ-ICP (Paper 2) | Point-LIO (Paper 5) |
|---|---|---|
| **Method** | GenZ-ICP (*IEEE RA-L*, Jan. 2025) | Point-LIO (*Advanced Intelligent Systems*, Jul. 2023) |
| **Sensors** | 3D LiDAR only (Velodyne, Ouster, Hesai) | 3D LiDAR (Livox, Velodyne, Ouster, Unitree) + tightly synchronized 6/9-axis IMU |
| **Dataset** | Newer College, MulRan, KITTI (`00–10`), HILTI-Oxford (`Exp07`), Ground-Challenge (`Corridor1/2`), SubT-MRS (`Long_Corridor`); **Our run:** KITTI `Seq. 04` | UrbanLoco (`ulhk_4–6`), NTU VIRAL, custom aggressive-motion rigs (`racing_drone`, `PULSAR`, 75 rad/s pendulum) |
| **Algorithmic Approach** | Scan-to-map ICP with PCA planarity classification; adaptively weights point-to-plane ($\alpha$) and point-to-point ($1-\alpha$) residuals based on planar correspondence ratio | Point-by-point Error-State iEKF (`ikd-Tree`) with a stochastic process-augmented kinematic model ($\dot{\boldsymbol{\omega}} = \mathbf{w}_\omega, \dot{\mathbf{a}} = \mathbf{w}_a$) treating IMU as measurement output |
| **Accuracy / Error** | **Paper:** KITTI `00–10` `0.51%` rel. trans. err; Newer College `0.46%`/`0.94%`; SubT-MRS `1.99 m` ATE RMSE.<br>**Our Measurement (KITTI `04`):** `0.3665 m` ATE RMSE, `0.2538 m` RPE (10 m) RMSE | **Paper:** UrbanLoco `ulhk_4` `2.17 m` ATE RMSE (vs. FAST-LIO2 `2.57 m`, Table 5); tracks stably up to `75 rad/s` under IMU saturation *(not replicated here)* |
| **Runtime / Bandwidth** | Scan-rate odometry (10 Hz native; ~0.5 s/scan on i7-8665U at `desired_num_voxelized_points=3000`) | High-bandwidth point-wise odometry output at **4–8 kHz** |
| **Hardware Used** | **Paper:** Standard desktop/workstation CPU.<br>**Our run:** HP EliteBook x360 (i7-8665U, 15 GiB RAM, Podman Ubuntu 22.04) | **Paper:** Onboard UAV/workstation CPUs + Livox Avia/built-in IMU (ROS 1 Noetic) |
| **Failure Cases** | Sudden aggressive rotations or severe vibrations where constant-velocity prior fails; unbounded drift on very long loops without loop closure | Geometrically degenerate environments (long featureless corridors/tunnels); missing per-point `time` fields; uncalibrated LiDAR-IMU extrinsics or sync jitter |
| **Strengths** | Resilient to one-directional corridor degeneracy (lowest Hessian condition number); no IMU calibration/sync required; generalizes across structured & unstructured scenes | Eliminates intra-scan motion distortion; immune to IMU saturation; 4–8 kHz output suitable for agile flight control |
| **Limitations** | **Author-stated:** LiDAR-only, lacks inertial fusion for aggressive motion (Sec. V, p. 8). No loop closure | High CPU/memory load from point-wise `ikd-Tree` updates; sensitive to dynamic objects and extrinsic/time-sync errors; vulnerable to corridor degeneracy |

---

## 3. Analytical Comparison

- **Which method performs better under which conditions?**
  - **GenZ-ICP** excels in **geometrically degenerate environments** (long corridors, tunnels) and **unstructured/mixed scenes** when motion is smooth, achieving `1.99 m` ATE RMSE on SubT-MRS `Long Corridor` where pure point-to-plane ICP drifts to `33.16 m` (Table VI, p. 6).
  - **Point-LIO** excels in **high-dynamic, aggressive-motion, and high-vibration** scenarios (racing drones, self-rotating UAVs up to `75 rad/s`) where scan-rate LiDAR-only odometry would suffer severe motion distortion and standard IMU-input filters would diverge from sensor saturation.
- **How does sensor fusion affect performance?**
  Fusing an IMU (as in Point-LIO) provides high-frequency inertial constraints that eliminate intra-scan distortion and stabilize rapid rotations. However, it introduces strict dependencies on hardware time-synchronization, LiDAR-IMU extrinsic calibration, and IMU noise/saturation parameters. GenZ-ICP trades away aggressive-motion resilience for plug-and-play LiDAR-only simplicity.
- **How does geometric degeneracy affect LiDAR-only odometry?**
  In long corridors, surface normals lie almost exclusively perpendicular to the corridor axis (walls, floor, ceiling). Point-to-plane ICP's translational Hessian $\bar{A}$ develops a near-zero eigenvalue along the corridor axis (high condition number), causing severe axial drift. GenZ-ICP prevents this ill-posed optimization by retaining point-to-point residuals (whose translational Hessian is $I_3$, condition number $= 1$) weighted by $(1-\alpha)$.
- **How does Point-LIO handle fast motion?**
  Instead of integrating raw IMU readings as deterministic inputs, Point-LIO augments true $\boldsymbol{\omega}$ and $\mathbf{a}$ into the state vector with stochastic random-walk dynamics and treats raw IMU measurements as observations updated point-by-point in an iEKF. Saturated IMU channels can be rejected without breaking state propagation.
- **Computational trade-offs:**
  GenZ-ICP downsamples each scan to ~2,000–3,000 voxelized points and solves a compact $6 \times 6$ linear least-squares system once per scan, keeping memory and CPU predictable. Point-LIO updates its `ikd-Tree` and iEKF at every individual point timestamp (4–8 kHz), demanding significantly higher per-point lookup and memory bandwidth.
- **Environment-specific failure modes:**
  Neither algorithm is universally superior: a **featureless long corridor** breaks standard point-to-plane LIO (including Point-LIO without degeneracy handling) while GenZ-ICP remains stable; conversely, a **high-speed acrobatic UAV** breaks LiDAR-only GenZ-ICP's constant-velocity assumption while Point-LIO tracks cleanly.

