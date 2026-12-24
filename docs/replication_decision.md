# Replication Target Decision

## Decision

We select **GenZ-ICP** (`cocel-postech/genz-icp`) as the Part 3 replication target.

---

## Evaluation of Candidates

| Criterion | GenZ-ICP (`cocel-postech/genz-icp`) | Point-LIO (`dfloreaa/point_lio_ros2`) |
|---|---|---|
| **Official ROS 2 Support** | First-party ROS 2 package (`genz_icp`) with `colcon` build and `odometry.launch.py` | Community ROS 2 port (`dfloreaa/point_lio_ros2`) of a ROS 1 repo (`hku-mars/Point-LIO`) |
| **Sensor Requirements** | LiDAR-only (`sensor_msgs/PointCloud2`) | LiDAR + IMU, tightly hardware-synchronized with mandatory per-point `time` field |
| **Build & Dependency Risk** | Low — standard C++ / Eigen / ROS 2 `colcon` build | Medium-High — requires `livox_ros_driver`/custom messages or exact `time` field + IMU tuning (`satu_acc`, `satu_gyro`, `acc_norm`) |
| **Dataset & Ground Truth Compatibility** | Pre-packaged `00.bag` (KITTI Seq. 00) + open KITTI ground truth (`data_odometry_poses.zip`) + `kitti.yaml` | Requires synchronized LiDAR+IMU bags with per-point timestamps and calibrated extrinsics |
| **Trajectory Output** | Publishes standard `nav_msgs/Odometry` and TF; easy to record/export to TUM format | Publishes high-rate (4–8 kHz) `nav_msgs/Odometry` and TF |
| **Documentation Quality** | Clear ROS 1 & ROS 2 build/run instructions, `rosbags-convert` guide, and parameter tuning guide | Focused on live hardware (Livox/Unitree); less turnkey for public ROS 2 bags |
| **Hardware Feasibility (i7-8665U, 15 GiB RAM)** | High — voxelized scan-to-map ICP runs comfortably on 4C/8T CPU | Medium — point-by-point `ikd-Tree` updates at 4–8 kHz are more CPU-intensive |

---

## Rationale

GenZ-ICP is the most practical, reliable, and scientifically reproducible target for Part 3 on our hardware:
1. It has **official, maintained ROS 2 support** in the authors' repository.
2. Being **LiDAR-only**, it avoids IMU synchronization, extrinsic calibration, and saturation-parameter mismatches that could confound a first replication.
3. It pairs directly with **KITTI Odometry `Seq. 00`**, where both the LiDAR bag and millimeter/centimeter-level ground-truth poses are openly accessible and supported by `evo`.

We will keep `cocel-postech/genz-icp` intact under `src/genz-icp` (as a Git submodule or pinned commit) and record its exact commit hash in `environment/versions.txt`.

