# Screen Recording Procedure

The assignment requires a screen recording demonstrating a real, working run of the odometry system, RViz2 visualization, and evaluation results.

## Recommended Recording Steps (Fedora 44 Workstation)

1. Start screen recording (e.g., GNOME built-in Screencast via `Ctrl+Alt+Shift+R` or OBS Studio).
2. Show the project workspace and environment versions:
   ```bash
   git status
   cat environment/versions.txt
   ```
3. Show the ROS 2 container build / `genz_icp` package verification:
   ```bash
   podman run --rm --security-opt label=disable -v "$(pwd):/ws" -w /ws genz-icp-ros2:humble \
     bash -c "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && ros2 pkg executables genz_icp"
   ```
4. Launch the live experiment with RViz2 visualization:
   ```bash
   ./scripts/run_odometry.sh
   ```
   - In RViz2 (`rviz/odometry.rviz`), show:
     - `/genz/local_map` (accumulated map)
     - `/genz/planar_points` (blue) and `/genz/non_planar_points` (red)
     - `/genz/trajectory` (estimated trajectory path)
     - `/genz/odometry` and TF frames
5. After playback completes, run the evaluation pipeline and inspect results:
   ```bash
   ./scripts/evaluate_trajectory.sh
   cat results/metrics/summary.csv
   ```
6. Open the generated plots in `results/plots/` (`trajectory_2d_kitti_04.png`, `ape_kitti_04.png`, `rpe_10m_kitti_04.png`).

