# Dataset Selection & Benchmark Investigation (Combination 9)

## 1. Cross-Paper Sequence Overlap Check

We investigated the benchmark datasets used by both papers in **Combination 9 (LiDAR group)**:

- **GenZ-ICP (Paper 2):** Newer College (`short experiment`, `long experiment`), MulRan (`KAIST`, `DCC`, `Riverside`, `Sejong`), KITTI Odometry (`Seq. 00–10`), **Hilti'22 (`Exp07 Long Corridor`)**, Ground-Challenge (`Corridor1`, `Corridor2`), and SubT-MRS (`Long_Corridor`).
- **FAST-LIVO2 (Paper 6):** **Hilti'22** (8 sequences including **`Long Corridor` / `Exp07`**), Hilti'23 (8 sequences), NTU VIRAL (9 sequences), and private handheld/UAV datasets.

**Finding:** The two papers **do share a common benchmark sequence: Hilti'22 `Exp07 Long Corridor`**.
- The official Hilti'22 dataset page (`hilti-challenge.com/dataset-2022.html`) links `Exp07 Long Corridor` to `Hilti-Research/hilti-slam-challenge-2022/ground_truth/exp07_long_corridor.txt` on Hugging Face.
- **Ground-Truth Format Verification:** Inspecting `exp07_long_corridor.txt` directly reveals **6 sparse 3-DoF Total Station reference positions** (`timestamp_s x y z` with dummy identity quaternions `0 0 0 1`, spaced `18–37 s` apart over `128.8 s`), rather than a dense 6-DoF trajectory:
  - **Can be computed:** Sparse 3-DoF translational ATE at those 6 checkpoint timestamps (and the official Hilti server evaluates submissions against millimeter-level checkpoints).
  - **Cannot be computed reliably:** Dense trajectory plots, 6-DoF orientation errors, or fixed-interval RPE (e.g., `10 m` or `1.0 s`), because consecutive checkpoints are `18–37 s` apart with no intermediate ground truth.

Because Part 3 requires **dense 6-DoF ground truth** to compute **both ATE and RPE** over fixed intervals and to plot continuous estimated-vs-ground-truth trajectories, we selected **KITTI Odometry `Seq. 04`** (a benchmark sequence of our replicated method, GenZ-ICP) for our ROS 2 replication.

---

## 2. Candidate Dataset Comparison

| Dataset & Sequence | Used By | Sensors | LiDAR Format | Ground Truth Availability | Download / Licensing | ROS 2 Compatibility | Verdict |
|---|---|---|---|---|---|---|---|
| **KITTI Odometry `Seq. 04`** | GenZ-ICP (Table III, p. 5) | Velodyne HDL-64E | Raw `.bin` + `timestamps.txt` converted to ROS 2 `.db3` (`/velodyne_points`) | **Open dense 6-DoF** (`04.txt`, 271 poses at 10 Hz, 1.3 MB on AWS S3) | `2011_09_30_drive_0016_sync.zip` (1.05 GiB) + `calib.zip` (4 KB); CC BY-NC-SA 3.0 | Smallest complete KITTI Odometry sequence (~28 s); official `kitti.yaml` included | **SELECTED** |
| **Hilti'22 `Exp07 Long Corridor`** | **GenZ-ICP** (Table IV, p. 6) & **FAST-LIVO2** (Table II, p. 13) | Hesai PandarXT-32 + camera + IMU | `sensor_msgs/PointCloud2` (`/hesai/pandar`) | **Public sparse 3-DoF** (`exp07_long_corridor.txt`: 6 Total Station points with `0 0 0 1` orientation) | `exp07_long_corridor.bag` (~11 GB) on Hugging Face | Convertible to `.db3`; `exp07.yaml` included, but sparse GT cannot support dense RPE or continuous GT plots | Not selected (sparse 3-DoF GT only) |
| **SubT-MRS `Long_Corridor`** | GenZ-ICP (Table VI, p. 6) | Velodyne VLP-16 | `sensor_msgs/PointCloud2` (`/velodyne_points`) | Hosted separately on external Google Drive/Baidu portals | `subt_mrs_long_corridor.zip` (1.24 GB) via SharePoint | Convertible to `.db3`; `long_corridor.yaml` included | Backup |
| **Ground-Challenge `Corridor1/2`** | GenZ-ICP (Table V, p. 6) | Velodyne VLP-16 | `sensor_msgs/PointCloud2` | Broken/missing GT links in upstream repo | Cloud links migrated/broken | `corridor.yaml` included | Rejected |
| **Newer College `short`** | GenZ-ICP (Table I, p. 5) | Ouster OS1-64 + IMU | `sensor_msgs/PointCloud2` | 10 Hz ICP-registered GT | 10 split `.bag` files (~25.5 min) | Large multi-GB download | Rejected |

---

## 3. Selected Benchmark Sequence: KITTI Odometry `Seq. 04`

- **Dataset:** KITTI Odometry Benchmark (Geiger et al., IJRR 2013).
- **Sequence:** `04` (`2011_09_30_drive_0016_sync`, straight urban road, ~394 m; raw drive has 279 scans `000000–000278` over `28.941 s`, while official KITTI Odometry `04.txt` provides `271` dense 6-DoF ground-truth poses for frames `000000–000270`).
- **Sensor & Topic:** Velodyne HDL-64E published on `/velodyne_points` (`sensor_msgs/msg/PointCloud2`).
- **Coordinate Conventions & Calibration:**
  - `velodyne`: $x$ forward, $y$ left, $z$ up.
  - `cam0` (KITTI GT `04.txt`): $x$ right, $y$ down, $z$ forward.
  - Ground-truth poses $T^{C_0}_{C_k}$ are transformed into the `velodyne` frame via $T^{V_0}_{V_k} = T_{\text{cam\_velo}}^{-1} \, T^{C_0}_{C_k} \, T_{\text{cam\_velo}}$ using `calib_velo_to_cam.txt`.
