# Paper Analysis: FAST-LIVO2

## Bibliographic Metadata & Verification

- **Title:** FAST-LIVO2: Fast, Direct LiDAR–Inertial–Visual Odometry
- **Authors:** Chunran Zheng, Wei Xu, Zuhao Zou, Tong Hua, Chongjian Yuan, Dongjiao He, Bingyang Zhou, Zheng Liu, Jiarong Lin, Fangcheng Zhu, Yunfan Ren, Rong Wang, Fanle Meng, and Fu Zhang
- **Journal:** *IEEE Transactions on Robotics* (T-RO)
- **Volume / Pages:** Vol. 41, pp. 326–346
- **Publication Year:** 2025 (formal journal issue year; Crossref record created November 19, 2024; accepted October 2024)
- **DOI:** `10.1109/TRO.2024.3502198`
- **arXiv Preprint:** `arXiv:2408.14035v2` (August 28, 2024)
- **Official Repository:** https://github.com/hku-mars/FAST-LIVO2 (ROS 2 port in assignment: `zhwl_1981/FASTLIVO2_ROS2`)

> **Bibliographic Discrepancy Note:** The assignment sheet cites Zheng et al. as *T-RO 2024*, whereas IEEE Crossref (`10.1109/TRO.2024.3502198`) records the formal print issue as **2025** (Vol. 41, pp. 326–346), with the DOI created in **November 2024** after October 2024 acceptance. Standard IEEE citation should list **2025** with DOI `10.1109/TRO.2024.3502198`.

---

## 1. Problem Addressed

Single-sensor odometry suffers from complementary failure modes: visual SLAM lacks direct metric depth and fails under textureless walls or severe illumination changes, while LiDAR SLAM lacks color and deteriorates in geometrically degenerate environments (e.g., narrow tunnels or single extended walls). Existing LiDAR-inertial-visual odometry (LIVO) systems either couple subsystems loosely, rely on computationally expensive feature extraction (ORB/FAST corners, LiDAR edge/plane features), or—like R3LIVE—perform dense pixel-level rendering that limits throughput and requires an accurate optical-flow prior. Furthermore, tightly fusing heterogeneous LiDAR and image measurements into a single Error-State Iterated Kalman Filter (ESIKF) introduces a **measurement dimension mismatch** and sensitivity to lighting changes and LiDAR close-range blind zones.

---

## 2. Method in 5 Steps

FAST-LIVO2 tightly fuses LiDAR, IMU, and camera measurements on a 19-DoF manifold state $\mathbf{x} \in SO(3) \times \mathbb{R}^{16}$ (including inverse camera exposure time $\tau$, Section IV-A, Eq. 2, p. 5) via the following sequential pipeline (Algorithm 1, p. 6):

1. **Scan Recombination (Section IV-B, p. 6):**
   Asynchronously sampled raw LiDAR points (100–500 kHz) are recombined into discrete scans aligned precisely to the camera sampling timestamps (e.g., 10 Hz) so both modalities update at the same time step $t_k$.

2. **IMU Forward & Backward Propagation (Section IV-C, p. 6):**
   High-rate IMU measurements (100–250 Hz) propagate the state $\hat{\mathbf{x}}$ and covariance $\hat{\mathbf{P}}$ forward from $t_{k-1}$ to $t_k$ as a prior, while backward propagation compensates intra-scan LiDAR motion distortion to $t_k$.

3. **Sequential ESIKF — LiDAR Point-to-Plane Update (Section IV-D & VI, pp. 6–8):**
   To avoid dimension mismatch between LiDAR and image residuals, the ESIKF performs a two-stage sequential Bayesian update ($p(\mathbf{x}|\mathbf{y}_l, \mathbf{y}_c) \propto p(\mathbf{y}_c|\mathbf{x}) p(\mathbf{y}_l|\mathbf{x}) p(\mathbf{x})$). First, raw downsampled LiDAR points are registered directly against plane priors in the unified voxel map (adapted from VoxelMap), updating $(\hat{\mathbf{x}}, \hat{\mathbf{P}})$.

4. **Sequential ESIKF — Sparse Direct Visual Update with Plane Priors & Exposure Estimation (Section IV-D & VII, pp. 6, 8–10):**
   Using the LiDAR-updated pose as prior, visible LiDAR map points with attached reference image patches (supplemented by **on-demand voxel raycasting** when LiDAR points are absent in blind zones) are projected into the current image across a 3-level image pyramid. Direct photometric residuals are minimized using **plane priors from LiDAR points** for affine patch warping while simultaneously estimating **inverse exposure time $\tau$** online.

5. **Unified Voxel Map & Dynamic Reference Patch Update (Section V, pp. 7–8):**
   Registered LiDAR points update the geometric voxel map, while newly aligned images attach or dynamically update reference patches (selecting high-parallax, well-textured inlier observations) and refine plane normals in a parallel thread.

---

## 3. Sensors and Datasets

- **Sensors:** 3D LiDAR (Livox Avia, Hesai PandarXT-32, Ouster OS1-128) + synchronized global-shutter RGB camera + 6-axis IMU, with pre-calibrated extrinsics ($^I\mathbf{T}_L$, $^C\mathbf{T}_I$) and hardware time synchronization.
- **Public Benchmark Datasets (Section VIII-A, Table II, p. 13):**
  - **Hilti'22** (Hilti SLAM Challenge 2022, 8 handheld sequences) and **Hilti'23** (Hilti SLAM Challenge 2023, 8 sequences)
  - **NTU VIRAL** (9 UAV sequences: `eee_01–03`, `nya_01–03`, `sbs_01–03`)
- **Private & Application Datasets (Sections VIII-B & IX, pp. 13–19):** Handheld indoor/outdoor retail street, UAV onboard autonomous flight with LiDAR degeneration, airborne mapping, and NeRF/mesh 3D reconstruction.

---

## 4. Evaluation Metrics

- **ATE RMSE [m]:** Absolute Trajectory Error Root Mean Square Error computed against ground truth (Table II, p. 13).
- **End-to-End Drift [m / %]:** Closed-loop / start-to-end drift on private sequences without full GT.
- **Per-Frame Computation Time [ms]:** Average processing time per frame broken down into LiDAR update and image update on Intel i7-10700K and ARM processors (Table III, p. 17).

---

## 5. Main Experimental Results (Directly from arXiv:2408.14035v2)

| Dataset | Sequence / Scope | Metric | FAST-LIVO2 | Notable Baselines | Table & Page |
|---|---|---|---|---|---|
| **All 25 Public Sequences** (Hilti'22, Hilti'23, NTU VIRAL) | Average across 25 sequences | **ATE RMSE [m]** | **0.044** | R3LIVE: 0.453, FAST-LIO2: 0.308, LVI-SAM: 1.483 | Table II, p. 13 |
| **Hilti'22** | `Exp04` (`Construction Upper 1`) / `Exp06` (`Construction Upper 3`) | ATE RMSE [m] | **0.029** / **0.075** | FAST-LIO2: 0.032 / 0.140 | Table II, p. 13 |
| **Hilti'22** | `Exp11` (`Lower Gallery`) / `Exp07` (`Long Corridor`) | ATE RMSE [m] | **0.024** / **0.067** | FAST-LIO2: 0.035 / diverge | Table II, p. 13 |
| **NTU VIRAL** | `eee_01` / `nya_01` / `sbs_01` | ATE RMSE [m] | **0.068** / **0.043** / **0.087** | R3LIVE: 0.077 / 0.056 / 0.095 | Table II, p. 13 |
| **Runtime (Intel i7-10700K)** | Average per frame | **Time [ms]** | **30.03** (`17.13` LiDAR + `12.90` Image) | R3LIVE: 45.65 ms, FAST-LIO2: 19.81 ms | Table III, p. 17 |
| **Runtime (ARM Cortex-A72/Khadas)** | Average per frame | **Time [ms]** | **78.44** | — | Table III, p. 17 |

---

## 6. Limitations

- **Author-Stated Limitation (Section XI "Conclusion and Future Work", p. 19):**
  The authors explicitly state: *"As an odometry, FAST-LIVO2 may have drifts over long distances. In the future, we could integrate loop closure and the sliding window optimization into FAST-LIVO2 to mitigate this long-term drift."*
- **Additional Operational Constraints:**
  - Requires strict **hardware synchronization** and pre-calibrated **LiDAR–IMU–camera extrinsics** (online extrinsic/intrinsic calibration is noted as sensitive under insufficient IMU excitation).
  - Direct photometric tracking can still fail under extreme darkness or sudden blinding glare if brightness constancy breaks down.

