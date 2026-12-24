# Dataset Selection & Benchmark Investigation

## 1. Cross-Paper Sequence Overlap Check

We investigated the benchmark datasets used by both papers in Combination 9:

- **GenZ-ICP** evaluates on: Newer College (`short experiment`, `long experiment`), MulRan (`KAIST`, `DCC`, `Riverside`, `Sejong`), KITTI Odometry (`Seq. 00–10`), HILTI-Oxford (`Exp07 Long Corridor`), Ground-Challenge (`Corridor1`, `Corridor2`), and SubT-MRS (`Long_Corridor`).
- **Point-LIO** evaluates on: UrbanLoco (`ulhk_4`, etc.), NTU VIRAL, and custom aggressive-motion sequences (`racing_drone.bag`, `PULSAR.bag`).

**Finding:** The two papers **do not share a common benchmark sequence** with reported results in both publications. Furthermore, Point-LIO requires hardware-synchronized LiDAR+IMU streams with per-point `time` fields, whereas GenZ-ICP's provided demo bags (e.g., `00.bag` and `subt_mrs_long_corridor.bag`) contain only `/velodyne_points`. Therefore, per the assignment instructions, we select a benchmark sequence reported by the replicated paper (**GenZ-ICP**) and document this explicitly.

---

## 2. Candidate Dataset Comparison

| Dataset & Sequence | Used By | Sensors | LiDAR Format | Ground Truth Availability | Download / Licensing | ROS 2 Compatibility | Verdict |
|---|---|---|---|---|---|---|---|
| **KITTI Odometry `Seq. 00`** | GenZ-ICP (Table III, p. 5) | Velodyne HDL-64E (LiDAR-only in `00.bag`) | `sensor_msgs/PointCloud2` (`/velodyne_points`) | **Openly available** (`data_odometry_poses.zip`, 1.3 MB on AWS S3, `200 OK`) | `00.zip` (7.0 GB) via GenZ-ICP SharePoint + S3 GT; CC BY-NC-SA 3.0 | ROS 1 `.bag` convertible to `.db3` via `rosbags-convert`; official `kitti.yaml` included | **SELECTED** |
| **SubT-MRS `Long_Corridor`** | GenZ-ICP (Table VI, p. 6) | Velodyne VLP-16 (LiDAR-only in demo bag) | `sensor_msgs/PointCloud2` (`/velodyne_points`) | Hosted separately on external Google Drive/Baidu portals | `subt_mrs_long_corridor.zip` (1.24 GB) via GenZ-ICP SharePoint | Convertible to `.db3`; `long_corridor.yaml` included | Backup (GT requires separate external portal) |
| **HILTI-Oxford `Exp07`** | GenZ-ICP (Table IV, p. 6) | Hesai PandarXT-32 + IMU | `sensor_msgs/PointCloud2` (`/hesai/pandar`) | **Withheld** (requires HILTI SLAM Challenge evaluation server) | HILTI Challenge portal | Convertible to `.db3`; `exp07.yaml` included | Rejected (no direct GT for local `evo` ATE/RPE) |
| **Ground-Challenge `Corridor1/2`** | GenZ-ICP (Table V, p. 6) | Velodyne VLP-16 | `sensor_msgs/PointCloud2` (`/velodyne_points`) | Missing/broken links noted in upstream GitHub issues (#7, #9) | Cloud links migrated/broken | `corridor.yaml` included | Rejected (GT unavailable) |
| **Newer College `short experiment`** | GenZ-ICP (Table I, p. 5) | Ouster OS1-64 + IMU | `sensor_msgs/PointCloud2` (`/os1_cloud_node/points`) | 10 Hz ICP-registered GT against Leica BLK360 map | 10 split `.bag` files (~25.5 min, 15,301 scans) | Convertible to `.db3`; `newer_college.yaml` included | Rejected (much larger download) |
| **UrbanLoco `ulhk_4`** | Point-LIO (Table 5) | Velodyne HDL-32E + IMU | `PointCloud2` with per-point `time` + IMU | UrbanLoco GT | Large urban driving bag | Requires `point_lio_ros2` + IMU extrinsics/saturation tuning | Not selected (GenZ-ICP chosen for Part 3) |

---

## 3. Selected Benchmark Sequence: KITTI Odometry `Seq. 00`

- **Dataset:** KITTI Odometry Benchmark (Geiger et al., CVPR 2012 / IJRR 2013).
- **Sequence:** `00` (urban residential driving, 4,541 LiDAR frames, ~454 s, ~3.7 km).
- **Sensor & Topic:** Velodyne HDL-64E published on `/velodyne_points` (`sensor_msgs/PointCloud2`).
- **Coordinate Conventions & Calibration:**
  - Velodyne LiDAR frame (`velodyne`): $x$ forward, $y$ left, $z$ up.
  - KITTI ground truth (`00.txt` in `data_odometry_poses.zip`) is provided in **left camera (`cam0`) coordinates** ($x$ right, $y$ down, $z$ forward) as 12-column $3 \times 4$ SE(3) transformation matrices per frame.
  - To compare GenZ-ICP's Velodyne-frame trajectory against KITTI ground truth, we will apply the official KITTI `calib.txt` extrinsic transformation `Tr` (Velodyne-to-cam0) or use `evo`'s SE(3) alignment (`--align` / Umeyama alignment) and document the exact frame convention and timestamp association.
- **Compatibility:** GenZ-ICP provides `ros/config/kitti.yaml` tuned specifically for KITTI, and the `00.bag` file converts cleanly to ROS 2 `.db3` using `rosbags-convert`.

