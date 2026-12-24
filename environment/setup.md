# Environment Setup Guide

## 1. Host Machine (Verified)

- **Laptop:** HP EliteBook x360 1030 G4
- **Host OS:** Fedora Linux 44 (Workstation Edition), Wayland (`wayland-0`) + XWayland (`:0`, `:1`)
- **CPU:** Intel Core i7-8665U @ 1.90 GHz (4 cores / 8 threads)
- **RAM:** 15 GiB + 8.0 GiB swap
- **GPU:** Intel UHD Graphics 620 (WhiskeyLake-U GT2)
- **Container Runtime:** Podman 5.8.9

Because ROS 2 Humble natively targets **Ubuntu 22.04 (Jammy)** and Fedora 44 lacks native ROS 2 Humble packages, we isolate the entire ROS 2 toolchain inside a Podman container (`genz-icp-ros2:humble`) without modifying the host OS.

---

## 2. Build the ROS 2 Humble Container

```bash
podman build -t genz-icp-ros2:humble -f environment/Containerfile environment/
```

The container includes:
- `docker.io/osrf/ros:humble-desktop` (Ubuntu 22.04.5 LTS, ROS 2 Humble, RViz2)
- `ros-humble-rosbag2`, `ros-humble-rosbag2-storage-default-plugins`, `ros-humble-rosbag2-storage-mcap`
- `libeigen3-dev`, Mesa DRI/OpenGL (`libgl1-mesa-dri`, `mesa-utils`) for Intel GPU RViz2 rendering
- Python packages: `rosbags==0.11.11`, `evo==1.38.0`, `numpy==2.2.6`, `matplotlib==3.10.9`

---

## 3. Build `genz_icp` with `colcon`

```bash
podman run --rm --security-opt label=disable \
  -v "$(pwd):/ws" -w /ws genz-icp-ros2:humble \
  bash -c "source /opt/ros/humble/setup.bash && colcon build --packages-select genz_icp --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install"
```

---

## 4. GUI / RViz2 Support on Fedora Wayland

To display RViz2 from inside the Podman container on Fedora 44 Wayland:

```bash
xhost +local: 2>/dev/null || true
podman run --rm -it --security-opt label=disable \
  -e DISPLAY="${DISPLAY:-:0}" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  --device /dev/dri \
  -v "$(pwd):/ws" -w /ws genz-icp-ros2:humble
```

---

## 5. Problems Encountered & Solutions

1. **Podman short-name image prompt:** `FROM osrf/ros:humble-desktop` triggered an interactive registry-selection prompt during `podman build`.
   - *Solution:* Qualified the base image explicitly as `FROM docker.io/osrf/ros:humble-desktop` in `environment/Containerfile`.
2. **Fedora SELinux volume labeling:** Mounting the host repo into Podman requires SELinux relabeling or disabling container label confinement.
   - *Solution:* Pass `--security-opt label=disable` when invoking `podman run`.
3. **SharePoint download throttling on `00.zip`:** The 7.0 GB `00.zip` SharePoint mirror throttled to ~146 KB/s (>12 hours).
   - *Solution:* Switched to **KITTI Odometry `Seq. 04`** (`2011_09_30_drive_0016_sync.zip`, 1.05 GiB on AWS S3), which is the smallest complete KITTI Odometry sequence with full Velodyne HDL-64E scans, calibration, and official ground truth (`04.txt`).

