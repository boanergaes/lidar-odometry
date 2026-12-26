# Dataset Selection & Benchmark Investigation (Combination 9)

## 1. Cross-Paper Sequence Overlap Check

We investigated the benchmark datasets used by both papers in **Combination 9 (LiDAR group)**:

- **GenZ-ICP (Paper 2):** Newer College (`short experiment`, `long experiment`), MulRan (`KAIST`, `DCC`, `Riverside`, `Sejong`), KITTI Odometry (`Seq. 00–10`), HILTI-Oxford 2022 (`Exp07 Long Corridor`), Ground-Challenge (`Corridor1`, `Corridor2`), and SubT-MRS (`Long_Corridor`).
- **FAST-LIVO2 (Paper 6):** Hilti'22 (`Exp04–06, 14–16, ...`), Hilti'23, NTU VIRAL (`eee_01–03`, `nya_01–03`, `sbs_01–03`), and private handheld/UAV datasets.

**Finding:** Although both papers evaluate on the **Hilti'22** challenge dataset family, they do **not** report quantitative results on a common sequence with openly downloadable ground truth (GenZ-ICP reports Hilti'22 `Exp07`, whose ground truth is withheld behind the Hilti evaluation server, and FAST-LIVO2 requires synchronized RGB camera + IMU + LiDAR streams). Therefore, we select a primary benchmark sequence from our replicated method (**GenZ-ICP**) with openly accessible sensor data and ground truth.

---

## 2. Candidate Dataset Comparison

| Dataset & Sequence | Used By | Sensors | LiDAR Format | Ground Truth Availability | Download / Licensing | ROS 2 Compatibility | Verdict |
|---|---|---|---|---|---|---|---|
| **KITTI Odometry `Seq. 04`** | GenZ-ICP (Table III, p. 5) | Velodyne HDL-64E | Raw `.bin` + `timestamps.txt` converted to ROS 2 `.db3` (`/velodyne_points`) | **Openly available** (`data_odometry_poses.zip`, `04.txt`, 1.3 MB on AWS S3) | `2011_09_30_drive_0016_sync.zip` (1.05 GiB) + `calib.zip` (4 KB); CC BY-NC-SA 3.0 | Smallest complete KITTI Odometry sequence (271 GT frames, ~28 s); official `kitti.yaml` included | **SELECTED** |
| **SubT-MRS `Long_Corridor`** | GenZ-ICP (Table VI, p. 6) | Velodyne VLP-16 | `sensor_msgs/PointCloud2` (`/velodyne_points`) | Hosted separately on external Google Drive/Baidu portals | `subt_mrs_long_corridor.zip` (1.24 GB) via SharePoint | Convertible to `.db3`; `long_corridor.yaml` included | Backup |
| **HILTI-Oxford `Exp07`** | GenZ-ICP (Table IV, p. 6) | Hesai PandarXT-32 + IMU | `sensor_msgs/PointCloud2` | **Withheld** (Hilti evaluation server only) | HILTI Challenge portal | No local GT for `evo` ATE/RPE | Rejected |
| **Ground-Challenge `Corridor1/2`** | GenZ-ICP (Table V, p. 6) | Velodyne VLP-16 | `sensor_msgs/PointCloud2` | Broken/missing GT links in upstream repo | Cloud links migrated/broken | `corridor.yaml` included | Rejected |
| **Newer College `short`** | GenZ-ICP (Table I, p. 5) | Ouster OS1-64 + IMU | `sensor_msgs/PointCloud2` | 10 Hz ICP-registered GT | 10 split `.bag` files (~25.5 min) | Large multi-GB download | Rejected |

---

## 3. Selected Benchmark Sequence: KITTI Odometry `Seq. 04`

- **Dataset:** KITTI Odometry Benchmark (Geiger et al., IJRR 2013).
- **Sequence:** `04` (`2011_09_30_drive_0016_sync`, straight urban road, ~394 m; raw drive has 279 scans `000000–000278` over `28.941 s`, while official KITTI Odometry `04.txt` provides `271` ground-truth poses for frames `000000–000270`).
- **Sensor & Topic:** Velodyne HDL-64E published on `/velodyne_points` (`sensor_msgs/msg/PointCloud2`).
- **Coordinate Conventions & Calibration:**
  - `velodyne`: $x$ forward, $y$ left, $z$ up.
  - `cam0` (KITTI GT `04.txt`): $x$ right, $y$ down, $z$ forward.
  - Ground-truth poses $T^{C_0}_{C_k}$ are transformed into the `velodyne` frame via $T^{V_0}_{V_k} = T_{\text{cam\_velo}}^{-1} \, T^{C_0}_{C_k} \, T_{\text{cam\_velo}}$ using `calib_velo_to_cam.txt`.
