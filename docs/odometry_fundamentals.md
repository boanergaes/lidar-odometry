# Part 1: How Odometry Works

Odometry is the incremental estimation of a robot's 6-DoF pose (3D position and orientation) over time using onboard sensor measurements. Unlike full SLAM, pure odometry does not perform global loop closure; instead, it integrates relative motion estimates sequentially.

---

## 1. Visual Odometry (VO)

Visual Odometry estimates camera motion from a sequence of images (monocular, stereo, or RGB-D) without relying on external positioning systems.

- **Image Acquisition:** A camera captures 2D intensity/color frames at a fixed frame rate (typically 20–60 Hz). Monocular cameras suffer from **scale ambiguity** (translation can only be recovered up to an unknown scale factor), whereas stereo or RGB-D cameras provide metric scale directly.
- **Feature Detection or Direct Processing:**
  - *Feature-based (indirect) VO* extracts salient keypoints and descriptors (e.g., ORB, SIFT, Shi-Tomasi corners) in each image.
  - *Direct VO* operates directly on pixel intensities (photometric error) in high-gradient regions without extracting explicit keypoints.
- **Feature Tracking / Matching:** Keypoints are tracked across consecutive frames via optical flow (e.g., KLT) or matched via descriptor distance, followed by outlier rejection (e.g., RANSAC).
- **Motion Estimation:** Relative camera rotation $R \in SO(3)$ and translation $t \in \mathbb{R}^3$ between frames are estimated using epipolar geometry (Essential/Fundamental matrix for 2D–2D correspondences) or Perspective-n-Point (PnP for 3D–2D correspondences), often refined via local bundle adjustment.
- **Pose Accumulation:** The global pose is updated by chaining relative transformations: $T_k = T_{k-1} \Delta T_{k-1,k}$.
- **Sources of Drift:** Because each step builds on the previous estimate, small per-frame errors (due to pixel noise, rolling-shutter distortion, inaccurate depth/triangulation, or scale drift in monocular VO) accumulate unboundedly over distance.
- **Role of an IMU (Visual-Inertial Odometry, VIO):** Note that pure VO uses only camera images; when fused with an IMU (forming **VIO**), the IMU provides high-rate angular velocity and linear acceleration that constrain rotation, recover metric scale in monocular setups, and bridge short visual dropouts.
- **Failure Case & Cause:** **Rapid motion in low-texture or dark environments** (e.g., a blank white hallway or unlit tunnel). Lack of visual features or severe motion blur prevents reliable feature tracking/matching, causing motion estimation to fail or diverge.

---

## 2. LiDAR Odometry (LO)

LiDAR Odometry estimates ego-motion by aligning consecutive 3D point clouds captured by a Light Detection and Ranging (LiDAR) sensor.

- **Scan Acquisition:** A 3D LiDAR emits laser pulses and measures time-of-flight to produce a 3D point cloud $\mathcal{P}_k$ per sweep (typically 10–20 Hz). Unlike cameras, LiDAR directly measures metric 3D range and is invariant to ambient lighting.
- **Point-Cloud Processing:** Raw scans are typically downsampled (e.g., voxel grid filtering) to reduce computation, filtered for range/outliers, and—when motion during a sweep is significant—compensated for motion distortion (deskewing).
- **Scan Registration:** The current scan is aligned to the previous scan (scan-to-scan) or to a local submap (scan-to-map) using **Iterative Closest Point (ICP)** variants:
  - *Point-to-point ICP* minimizes Euclidean distance between nearest-neighbor points.
  - *Point-to-plane ICP* minimizes distance along estimated surface normals.
  - *G-ICP / NDT* models local point distributions probabilistically.
- **Relative Motion Estimation:** An iterative nonlinear least-squares solver (e.g., Gauss-Newton or Levenberg-Marquardt) solves for the rigid-body increment $\Delta T \in SE(3)$ that minimizes registration residuals.
- **Pose Accumulation:** The current pose is chained onto the previous pose ($T_k = T_{k-1} \Delta T$), and the registered scan is merged into the local map.
- **Sources of Drift:** Drift arises from sparse/noisy range measurements at long distances, inaccurate surface normal estimation in unstructured scenes, dynamic objects (cars, pedestrians), uncompensated intra-scan motion distortion, and finite voxelization resolution.
- **Role of an IMU (LiDAR-Inertial Odometry, LIO):** Pure LO uses only LiDAR scans; when fused with an IMU (forming **LIO**), the IMU provides an accurate high-frequency motion prior for scan deskewing, stabilizes pose estimation during aggressive rotations, and constrains motion during brief LiDAR degeneracy.
- **Failure Case & Cause:** **Geometric degeneracy in long, featureless corridors or tunnels.** Because walls, floor, and ceiling only constrain translation perpendicular to the corridor and not along its longitudinal axis, the Hessian matrix of point-to-plane ICP becomes ill-conditioned, causing severe axial pose drift or divergence.

