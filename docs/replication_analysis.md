# Replication Analysis, Method Comparison (Part 4), and Sensitivity Study (Part 6)

## 1. Comparison with the Original GenZ-ICP Paper (Part 3.4)

In the GenZ-ICP paper (Lee et al., *IEEE RA-L*, Jan. 2025, Table III, p. 5), the authors report an average **Relative Translational Error of 0.51%** across **KITTI Odometry `Seq. 00–10`** using the KITTI devkit protocol (average drift over 100 m–800 m sub-sequences).

In our verified baseline (`kitti_04_baseline_r0p2`), we evaluated the official ROS 2 implementation (`cocel-postech/genz-icp`, commit `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`) on **KITTI Odometry `Seq. 04`** (`2011_09_30_drive_0016_sync`, ~394 m straight urban road). Over **263** exact-timestamp-matched pose pairs (frames `000002–000270`, verified in [docs/trajectory_association_audit.md](trajectory_association_audit.md)):

| Metric | Paper Result (GenZ-ICP, Table III / V–VI) | Our Result (`kitti_04_baseline_r0p2`, 263 pairs) | Explanation of Differences |
|---|---|---|---|
| **KITTI Rel. Trans. Error (%)** | **0.51%** (mean over `Seq. 00–10`, Table III, p. 5) | *Not directly computed* (`ATE RMSE / 394 m ≈ 0.093%`) | The paper averages 100–800 m segment drift across 11 sequences (`00–10`), whereas our run evaluates single-sequence `Seq. 04` using `evo` ATE/RPE. |
| **ATE RMSE [m]** | Not reported for KITTI (`0.20–0.24 m` on Ground-Challenge, `1.99 m` on SubT-MRS, Tables V–VI, p. 6) | **0.3679 m** (Mean: `0.3130 m`, Median: `0.2639 m`, Std: `0.1933 m`, Min: `0.1058 m`, Max: `1.7455 m`) | Low global drift on `Seq. 04`; the `1.7455 m` max occurs at frame `000002` because frames `000000–000001` were missed during `ros2 bag play` Fast-DDS startup. |
| **RPE RMSE (10 m) [m]** | Not reported for KITTI (`0.06–0.14 m` frame-to-frame on Ground-Challenge, Table V) | **0.2540 m** (Mean: `0.1437 m`, Median: `0.1029 m`, Std: `0.2094 m`, Max: `1.3340 m`) | Reflects 10 m relative translation error; 6 mid-run `KeepLast(1)` drops at `0.2x` (`263/269` matched) contribute to local max variance. |
| **RPE RMSE (10 frames ≈ 1.0 s) [m]** | Not reported for KITTI | **0.3045 m** (Mean: `0.1915 m`, Median: `0.1517 m`, Std: `0.2367 m`, Max: `1.3285 m`) | Measures ~1 s relative motion accuracy under `kitti.yaml`. |

---

## 2. Part 4 — Comparison of GenZ-ICP (Paper 2) and FAST-LIVO2 (Paper 6)

| Attribute | GenZ-ICP (Paper 2) | FAST-LIVO2 (Paper 6) |
|---|---|---|
| **Method** | GenZ-ICP (*IEEE RA-L*, Jan. 2025) | FAST-LIVO2 (*IEEE T-RO*, 2025 / `arXiv:2408.14035`) |
| **Sensors** | 3D LiDAR only (Velodyne, Ouster, Hesai) | 3D LiDAR + global-shutter RGB camera + 6-axis IMU (hardware-synchronized) |
| **Datasets** | Newer College, MulRan, KITTI (`00–10`), **Hilti'22 (`Exp07`)**, Ground-Challenge, SubT-MRS; **Our run:** KITTI `Seq. 04` | **Hilti'22 (`Exp07 Long Corridor`, etc.)**, Hilti'23, NTU VIRAL (25 public sequences) + private handheld/UAV datasets |
| **Core Algorithm** | Scan-to-map ICP with PCA planarity classification; adaptively weights point-to-plane ($\alpha$) and point-to-point ($1-\alpha$) residuals | Direct ESIKF with sequential update (LiDAR point-to-plane then sparse direct image patch alignment) on a unified voxel map with LiDAR plane priors, on-demand raycasting, and online exposure estimation |
| **Accuracy** | **Paper:** KITTI `00–10` `0.51%` rel. trans. err; **Hilti'22 `Exp07` HILTI Score: `33.33`** (Table IV, p. 6); SubT-MRS `1.99 m` ATE RMSE.<br>**Our Measurement (KITTI `04`):** `0.3679 m` ATE RMSE, `0.2540 m` RPE (10 m) | **Paper (Table II, p. 13):** **`0.067 m` ATE RMSE on Hilti'22 `Long Corridor` (`Exp07`)**; `0.044 m` average ATE RMSE across 25 public sequences (vs. FAST-LIO2 `0.308 m`, R3LIVE `0.453 m`) *(not replicated here)* |
| **Runtime** | Scan-rate (10 Hz native; ~0.5 s/scan on i7-8665U at `desired_num_voxelized_points=3000`, `voxel_size=0.6`) | **30.03 ms/frame** on Intel i7-10700K (`17.13 ms` LiDAR + `12.90 ms` image); `78.44 ms` on ARM (Table III, p. 17) |
| **Hardware** | **Paper:** Workstation CPU.<br>**Our run:** Intel i7-8665U (4C/8T), 15 GiB RAM | **Paper:** Intel i7-10700K desktop & ARM onboard UAV computer (Livox Avia + Hikrobot/FLIR camera + IMU) |
| **Failure Cases** | Aggressive rotations/vibrations (constant-velocity prior without IMU); unbounded drift on long loops | Simultaneous visual-and-LiDAR degeneracy; severe illumination shock exceeding exposure model; uncalibrated extrinsics or sync jitter |
| **Limitations** | **Author-stated (Sec. V, p. 8):** LiDAR-only, lacks inertial fusion for aggressive motion. No loop closure | **Author-stated (Sec. XI, p. 19):** Pure odometry accumulates long-distance drift (no loop closure or sliding-window optimization). Requires strict multi-sensor calibration & sync |

### Analytical Discussion
- **Shared Sequence (`Hilti'22 Exp07 Long Corridor`) & Protocol Differences:** Both papers evaluate on **Hilti'22 `Exp07 Long Corridor`**, where FAST-LIVO2 reports **`0.067 m` ATE RMSE** (Table II, p. 13) and GenZ-ICP reports a **HILTI Score of `33.33`** (Table IV, p. 6, outperforming KISS-ICP's `0.00` and DLO's `13.33`). Because GenZ-ICP reports the challenge checkpoint score (`33.33`) rather than `evo` ATE RMSE on `Exp07`, and FAST-LIVO2 evaluates via the Hilti server using LiDAR + camera + IMU, these two numbers cannot be treated as identical-protocol metrics. Qualitatively, FAST-LIVO2 achieves millimeter-to-centimeter accuracy in `Exp07` by combining visual patch alignment with LiDAR and IMU, whereas GenZ-ICP demonstrates strong degeneracy robustness using LiDAR alone (`33.33` vs. `0.00` for KISS-ICP). Across all 25 multi-sensor sequences, FAST-LIVO2 averages `0.044 m` ATE RMSE, which is likewise not directly comparable to our `0.3679 m` KITTI `Seq. 04` LiDAR-only run due to different sensors, datasets, and hardware.
- **Effect of Sensor Configuration:** GenZ-ICP requires only a single 3D LiDAR (`PointCloud2`), making deployment straightforward with zero extrinsic or hardware-sync requirements. FAST-LIVO2's tri-modal fusion provides strong robustness against single-sensor failure (e.g., visual alignment bridges LiDAR blind zones and corridors) at the cost of strict hardware synchronization and LiDAR–IMU–camera extrinsic calibration.
- **Computational Trade-Offs:** GenZ-ICP maintains a compact voxelized local map and solves a single $6 \times 6$ linear least-squares problem per scan. FAST-LIVO2 maintains a unified geometric-and-photometric voxel map with a parallel normal-refinement thread and multi-level image-pyramid alignment (`30.03 ms/frame` on an 8-core i7-10700K).
- **Environmental Complementarity:** In featureless long corridors with poor lighting, GenZ-ICP's adaptive point-to-point weighting preserves translational observability without relying on camera texture. In dynamic, high-speed UAV flight or LiDAR close-range blind zones, FAST-LIVO2's IMU propagation and on-demand visual raycasting prevent tracking loss.

---

## 3. Part 6 — Voxel Size Sensitivity Analysis (`KITTI Seq. 04`, `--rate 0.2`)

To measure the sensitivity of GenZ-ICP to `voxel_size` while holding the dataset (`KITTI Seq. 04`), playback rate (`0.2x`), and all other `kitti.yaml` parameters constant:

| Run ID | `voxel_size` [m] | Recorded Poses | Matched GT Pairs | ATE RMSE [m] | ATE Max [m] | RPE (10 m) RMSE [m] | RPE (10 f) RMSE [m] |
|---|---|---|---|---|---|---|---|
| `kitti_04_voxel0p3_r0p2` | `0.3` | `157` | `154` | `32.6249` | `98.0274` | `9.0124` | `14.7238` |
| **`kitti_04_baseline_r0p2`** | **`0.6`** | `271` | `263` | `0.3679` | `1.7455` | `0.2540` | `0.3045` |
| `kitti_04_voxel1p0_r0p2` | `1.0` | `267` | `260` | **`0.2961`** | **`0.9263`** | **`0.1209`** | **`0.1633`** |

### Interpretation
1. **Why `voxel_size = 0.3 m` degraded (`32.6249 m` ATE RMSE):** Finer voxelization substantially increased the number of map voxels and per-scan nearest-neighbor/PCA compute time on the i7-8665U, exceeding the `0.5 s` (`0.2x`) playback period and causing `KeepLast(1)` QoS to drop ~44% of scans (`157` recorded vs. `271` baseline). Large inter-scan gaps broke the constant-velocity prior. Therefore, **this result demonstrates a real-time CPU throughput bottleneck rather than an inherent geometric accuracy defect of smaller voxels**.
2. **Controlled comparison (`0.6 m` vs. `1.0 m`):** With comparable frame counts (`263` vs. `260` matched pairs), `voxel_size = 1.0 m` achieved lower ATE RMSE (`0.2961 m` vs. `0.3679 m`) and lower 10 m RPE RMSE (`0.1209 m` vs. `0.2540 m`). Coarser voxelization reduced per-scan compute (avoiding the startup/local spikes seen in `0.6 m`, lowering max ATE from `1.7455 m` to `0.9263 m`) and smoothed noisy roadside vegetation normals on this straight high-speed urban road.
