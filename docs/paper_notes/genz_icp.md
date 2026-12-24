# Paper Analysis: GenZ-ICP

## Bibliographic Metadata & Verification

- **Title:** GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting
- **Authors:** Daehan Lee, Hyungtae Lim, and Soohee Han
- **Journal:** *IEEE Robotics and Automation Letters* (RA-L)
- **Volume / Issue / Pages:** Vol. 10, No. 1, pp. 152–159
- **Publication Year:** January 2025 (formal print/issue date)
- **Online / Acceptance Dates:** Manuscript received July 15, 2024; revised October 8, 2024; accepted October 31, 2024 (preprint header: "ACCEPTED NOVEMBER, 2024"; Crossref record created November 14, 2024)
- **DOI:** `10.1109/LRA.2024.3498779`
- **arXiv Preprint:** `arXiv:2411.06766v1` (November 11, 2024)
- **Official Repository:** https://github.com/cocel-postech/genz-icp

> **Bibliographic Discrepancy Note:** The assignment refers to GenZ-ICP as "RA-L 2024", whereas the official repository BibTeX lists 2025 with a 2024 DOI. Crossref metadata (`10.1109/LRA.2024.3498779`) confirms both are consistent: the paper was accepted on October 31, 2024 and its DOI was minted in November 2024, while the formal journal issue publication date is **January 2025** (Vol. 10, No. 1, pp. 152–159). Standard IEEE citation should use **Jan. 2025** with DOI `10.1109/LRA.2024.3498779`.

---

## 1. Problem Addressed

LiDAR odometry estimates a robot's 6-DoF pose by registering consecutive LiDAR scans against a local map. Existing state-of-the-art LiDAR and LiDAR-inertial odometry systems (e.g., KISS-ICP, CT-ICP, FAST-LIO2, DLO, MAD-ICP) typically rely on a **single error metric** for Iterative Closest Point (ICP) registration:

- **Point-to-point ICP** works reliably across diverse environments because it does not depend on surface normals, but it is less accurate in structured urban/indoor scenes because it ignores local surface geometry (normals).
- **Point-to-plane ICP** achieves high accuracy in structured environments, but degrades in unstructured environments (e.g., forests) where noisy 3D points produce unreliable normal estimates, and **suffers severe pose drift or divergence in geometrically degenerate environments** such as long, featureless corridors or tunnels.
- **Generalized-ICP (G-ICP) / VGICP** models all local neighborhoods as planes (plane-to-plane), which can introduce approximation errors in non-planar regions.

GenZ-ICP is motivated by the need for a **LiDAR-only** odometry method that generalizes across both structured and unstructured scenes while remaining resilient to **one-directional geometric degeneracy** (such as long corridors) without requiring external sensors like IMUs or wheel/leg encoders.

---

## 2. Method in 5 Steps

GenZ-ICP estimates the rigid body transformation $T_L^M \in SE(3)$ aligning the current LiDAR scan $\mathcal{P}^L$ to the local map $\mathcal{Q}^M$ through the following pipeline (Section III, pp. 2–5):

1. **Initial Pose Prediction & Scan Transformation:**
   The current LiDAR scan $\mathcal{P}^L$ is transformed into the map frame $M$ using the previously estimated odometry / constant-velocity motion prior, and correspondences $(p, q)$ are established against the local map $\mathcal{Q}^M$ (scan-to-map matching).

2. **Planarity Classification (Section III-B, Eq. 3):**
   For each correspondence, neighboring points in the local map are queried. If the number of neighbors is below a threshold $\tau_{\text{num}}$, the normal is deemed unreliable and the correspondence is classified as **non-planar**. Otherwise, Principal Component Analysis (PCA) is performed on the neighbors to obtain eigenvalues $\lambda_1 > \lambda_2 > \lambda_3$, and the local surface variation $\frac{\lambda_3}{\lambda_1 + \lambda_2 + \lambda_3}$ is evaluated:
   $$\psi(\lambda_1, \lambda_2, \lambda_3) = \begin{cases} 1, & \text{if } \frac{\lambda_3}{\lambda_1 + \lambda_2 + \lambda_3} < \tau_{\text{planar}} \quad (\text{planar}) \\ 0, & \text{otherwise} \quad (\text{non-planar}) \end{cases}$$

3. **Dual Residual & Jacobian Formulation (Sections III-C & III-D, Eqs. 4–11):**
   - **Planar correspondences ($N_{\text{pl}}$ pairs):** Use the **point-to-plane** residual $e_{\text{pl}} = (Rp + t - q) \cdot n \in \mathbb{R}$, linearized via small-angle approximation ($R \approx I_3 + [r]_\times$) with Jacobian $J_{\text{pl}} = [n^T, (p \times n)^T] \in \mathbb{R}^{1 \times 6}$.
   - **Non-planar correspondences ($N_{\text{po}}$ pairs):** Use the **point-to-point** residual $e_{\text{po}} = Rp + t - q \in \mathbb{R}^3$, linearized with Jacobian $J_{\text{po}} = [I_3, -[p]_\times] \in \mathbb{R}^{3 \times 6}$.

4. **Adaptive Weighting Based on Scene Geometry (Section III-E, Eqs. 2, 14):**
   Instead of a fixed weight (e.g., $\alpha = 0.5$, which fails when transitioning between structured and unstructured scenes), GenZ-ICP sets the adaptive weight $\alpha \in [0, 1]$ as the ratio of planar correspondences to total correspondences:
   $$\alpha = \frac{N_{\text{pl}}}{N_{\text{pl}} + N_{\text{po}}}$$
   The joint objective is:
   $$\hat{R}, \hat{t} = \arg\min_{R \in SO(3), t \in \mathbb{R}^3} \alpha \sum_{j=1}^{N_{\text{pl}}} \|e_{\text{pl}, j}\|^2 + (1 - \alpha) \sum_{k=1}^{N_{\text{po}}} \|e_{\text{po}, k}\|^2$$

5. **Well-Conditioned Linear Least-Squares Optimization & Local Map Update (Sections III-E & III-F, Eqs. 12–15):**
   The linearized system $\hat{\Delta} = \arg\min_{\Delta \in \mathbb{R}^6} \|A\Delta + b\|^2$ is solved iteratively until convergence, and the local map $\mathcal{Q}^M$ is updated. Because the translational Hessian of point-to-point residuals is $I_3$ (condition number = 1), blending $(1-\alpha) J_{\text{po}}^T J_{\text{po}}$ keeps the translational Hessian $\bar{A} \in \mathbb{R}^{3 \times 3}$ well-conditioned even in long corridors where surface normals lack constraints along the corridor axis.

---

## 3. Sensors and Datasets

- **Sensors:** 3D spinning LiDAR sensors only (no IMU, camera, or wheel/leg encoders required by GenZ-ICP). Datasets in the paper use Ouster OS1-64 (Newer College), Ouster OS1-64 (MulRan), Velodyne HDL-64E (KITTI), Hesai PandarXT-32 (HILTI-Oxford), Velodyne VLP-16 / HDL-32E (Ground-Challenge / SubT-MRS).
- **Benchmark Datasets & Sequences:**
  - *General Environments:*
    - **Newer College:** `short experiment`, `long experiment`
    - **MulRan:** `KAIST`, `DCC`, `Riverside`, `Sejong`
    - **KITTI Odometry:** `Seq. 00–10`
  - *Degenerate (Corridor) Environments:*
    - **HILTI-Oxford (2022):** `Exp07 Long Corridor`
    - **Ground-Challenge:** `Corridor1` (zigzag), `Corridor2` (straight forward)
    - **SubT-MRS (ICCV 2023):** `Long Corridor`
- **Calibration & Synchronization:** Only requires valid per-scan `sensor_msgs/PointCloud2` messages; no cross-sensor extrinsic calibration or hardware IMU-LiDAR synchronization is needed.

---

## 4. Evaluation Metrics

- **Relative Translational Error (%):** KITTI-style relative translational drift percentage over trajectory segments (used in Tables I–III, pp. 5).
- **Absolute Pose Error (APE) [m]:** Global trajectory error (Mean, Max, RMSE, Stdev.) computed using `evo` after trajectory alignment (Tables V–VI, p. 6).
- **Relative Pose Error (RPE) [m]:** Local frame-to-frame / segment translational error (Mean, Max, RMSE, Stdev.) computed using `evo` (Tables V–VI, p. 6).
- **HILTI SLAM Challenge Score:** Weighted score based on APE at millimeter-level reference checkpoints (`<1 cm`, `<3 cm`, `<6 cm`, `<10 cm`, `>=10 cm`) (Table IV, p. 6).
- **Condition Number ($\sqrt{\lambda_{\max}/\lambda_{\min}}$):** Observability metric of the translational Hessian $\bar{A}$ to quantify numerical stability under degeneracy (Fig. 5, p. 7).

---

## 5. Main Experimental Results (Directly from Paper)

| Dataset | Sequence | Metric | GenZ-ICP (Ours) | Best / Notable Baseline | Table & Page |
|---|---|---|---|---|---|
| Newer College | `short experiment` | Rel. Trans. Error (%) | **0.46%** | CT-ICP (SLAM): 0.48%, KISS-ICP: 0.51% | Table I, p. 5 |
| Newer College | `long experiment` | Rel. Trans. Error (%) | 0.94% | CT-ICP (SLAM): **0.58%**, KISS-ICP: 0.96% | Table I, p. 5 |
| MulRan | `KAIST` / `Sejong` | Rel. Trans. Error (%) | **2.27%** / **4.62%** | KISS-ICP: 2.28% / 4.69% | Table II, p. 5 |
| MulRan | `DCC` / `Riverside` | Rel. Trans. Error (%) | 2.39% / 3.01% | KISS-ICP: **2.34%** / **2.89%** | Table II, p. 5 |
| KITTI | `Seq. 00–10` | Rel. Trans. Error (%) | 0.51% | KISS-ICP: **0.50%**, CT-ICP: 0.53% | Table III, p. 5 |
| HILTI-Oxford | `Exp07 Long Corridor` | HILTI Score | **33.33** | Zhang et al.: 23.33, DLO: 13.33, KISS-ICP: 0.00 | Table IV, p. 6 |
| Ground-Challenge | `Corridor1` (zigzag) | APE RMSE / RPE RMSE [m] | **0.24** / **0.06** | Zhang et al.: 0.28 / 0.06, KISS-ICP: 2.17 / 0.15 | Table V, p. 6 |
| Ground-Challenge | `Corridor2` (straight) | APE RMSE / RPE RMSE [m] | **0.20** / **0.14** | Zhang et al.: 0.28 / 0.14, CT-ICP: 1.30 / 0.14 | Table V, p. 6 |
| SubT-MRS | `Long Corridor` | APE RMSE / RPE RMSE [m] | **1.99** / **0.09** | KISS-ICP: 8.72 / 0.14, Point-to-plane: 33.16 / 0.68 | Table VI, p. 6 |

---

## 6. Limitations

- **Author-Stated Limitation (Section V, p. 8):** The authors explicitly note that GenZ-ICP is a LiDAR-only odometry framework and state that *"there is still room for improvement. Future work will be devoted to applying GenZ-ICP to a LiDAR-inertial odometry framework to enhance the robustness against aggressive motion."*
- **Our Observations:**
  - Without an IMU, GenZ-ICP relies on a constant-velocity motion prior, which can struggle under sudden, aggressive angular accelerations or severe vibration.
  - Because it is an odometry-only system (no loop closure), global drift accumulates over very long trajectories (e.g., 0.94% on Newer College `long experiment` vs. 0.58% for CT-ICP with loop closure).

