# Trajectory-Association Audit — `kitti_04_baseline_r0p2`

## 1. Summary Counts

| Category | Count | Details / Frame Indices |
|---|---|---|
| **Original LiDAR input messages** | `279` | Raw `2011_09_30_drive_0016_sync` frames `000000–000278` (`1317383440.349304438` – `1317383469.290690660`) |
| **Original estimated pose count** | `271` | `est_kitti_04_baseline_r0p2.txt` (`1317383440.557621956` = frame `000002` – `1317383469.290690660` = frame `000278`) |
| **Original ground-truth pose count** | `271` | `gt_kitti_04_baseline_r0p2.txt` (`1317383440.349304438` = frame `000000` – `1317383468.458012819` = frame `000270`) |
| **Matched pose pairs** | **`263`** | Exact 1:1 timestamp matches within `000002–000270` (`max_dt = 0.000000000 s`, `mean_dt = 0.000000000 s`) |
| **Unmatched estimated poses (beyond GT)** | `8` | Frames `[271, 272, 273, 274, 275, 276, 277, 278]` (outside official KITTI Odometry `Seq. 04` range `000000–000270`) |
| **Unmatched ground-truth poses** | `8` | Frames `[0, 1, 150, 159, 189, 206, 218, 228]` (`0, 1` missed during Fast-DDS publisher startup; `6` dropped mid-run under `KeepLast(1)`) |

> **Key Finding:** The equality `271 == 271` between `est` and `gt` was coincidental (`271 - 8 + 8 = 271`). However, `evo`'s `sync.associate_trajectories(..., max_diff=0.01)` cleanly rejected all 8 out-of-range estimated poses (`271–278`) and all 8 unmatched GT poses, associating **exactly 263 valid pairs** with **zero timestamp error** (`0.000000000 s`).

---

## 2. Timestamp Association & Alignment Methodology

- **Timestamp Association:** `evo` associates TUM timestamps using `max_diff = 0.01 s` (verified explicitly with `--t_max_diff 0.001`). Every matched pair has `|t_est - t_gt| = 0.000000000 s`.
- **First & Last Matched Frames:**
  - First matched pose: `1317383440.557621956` -> KITTI frame `000002` (`dt = 0.000000000 s`).
  - Last matched pose: `1317383468.458012819` -> KITTI frame `000270` (`dt = 0.000000000 s`, does **not** extend beyond official GT).
- **Verified Evaluation Trajectory:** To ensure plots also exclude frames `271–278`, we created separate filtered TUM files preserving the original 271-pose files intact:
  - `results/runs/kitti_04_baseline_r0p2/trajectories/est_valid263_kitti_04_baseline_r0p2.txt`
  - `results/runs/kitti_04_baseline_r0p2/trajectories/gt_valid263_kitti_04_baseline_r0p2.txt`
- **Alignment Methodology:** Rigid 6-DoF SE(3) Umeyama alignment (`-a`, no scale factor) after transforming KITTI `04.txt` poses from `cam0` to `velodyne` via $T_{\text{cam\_velo}}^{-1} \, T^{C_0}_{C_k} \, T_{\text{cam\_velo}}$.

---

## 3. Final Verified ATE & RPE (`263` Valid Matched Pairs)

| Metric | Alignment / Interval | RMSE [m] | Mean [m] | Median [m] | Std [m] | Min [m] | Max [m] |
|---|---|---|---|---|---|---|---|
| **ATE** (`evo_ape tum -a --t_max_diff 0.001`) | Full trajectory (263 pairs) | **0.367893** | 0.313037 | 0.263946 | 0.193270 | 0.105768 | 1.745520 |
| **RPE** (`evo_rpe tum -a --t_max_diff 0.001`) | `10.0 m` distance interval | **0.253966** | 0.143689 | 0.102948 | 0.209409 | 0.028271 | 1.334049 |
| **RPE** (`evo_rpe tum -a --t_max_diff 0.001`) | `10 frames` (~1.0 s) | **0.304453** | 0.191498 | 0.151725 | 0.236685 | 0.021599 | 1.328530 |

These values match `summary.csv` bit-for-bit, confirming that all previously reported `evo` metrics for `kitti_04_baseline_r0p2` were already computed strictly over the `263` valid matched frame pairs.

