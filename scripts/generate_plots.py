#!/usr/bin/env python3
"""Extract evo JSON stats to summary JSON/CSV and generate clean 2D/3D trajectory plots."""

import csv
import json
from pathlib import Path
import zipfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_tum(path: Path) -> np.ndarray:
    data = np.loadtxt(path, dtype=np.float64)
    return data  # cols: t, x, y, z, qx, qy, qz, qw


def extract_evo_stats(zip_path: Path) -> dict:
    with zipfile.ZipFile(zip_path, "r") as zf:
        with zf.open("stats.json") as f:
            return json.load(f)


def umeyama_align(est_xyz: np.ndarray, gt_xyz: np.ndarray) -> np.ndarray:
    """Rigid SE(3) alignment (no scaling) from est_xyz to gt_xyz."""
    mu_e = est_xyz.mean(axis=0)
    mu_g = gt_xyz.mean(axis=0)
    E = est_xyz - mu_e
    G = gt_xyz - mu_g
    H = E.T @ G
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    t = mu_g - R @ mu_e
    return (R @ est_xyz.T).T + t


def main() -> None:
    root = Path(__file__).resolve().parent.parent
    metrics_dir = root / "results" / "metrics"
    plots_dir = root / "results" / "plots"
    traj_dir = root / "results" / "trajectories"
    plots_dir.mkdir(parents=True, exist_ok=True)

    summary = {}
    for name, fname in [
        ("ate_se3", "ape_kitti_04.zip"),
        ("rpe_10m", "rpe_10m_kitti_04.zip"),
        ("rpe_1s", "rpe_1s_kitti_04.zip"),
    ]:
        zp = metrics_dir / fname
        if zp.exists():
            summary[name] = extract_evo_stats(zp)

    (metrics_dir / "summary.json").write_text(json.dumps(summary, indent=2))

    with open(metrics_dir / "summary.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["metric", "rmse", "mean", "median", "std", "min", "max"])
        for name, stats in summary.items():
            writer.writerow([
                name,
                f"{stats.get('rmse', 0):.6f}",
                f"{stats.get('mean', 0):.6f}",
                f"{stats.get('median', 0):.6f}",
                f"{stats.get('std', 0):.6f}",
                f"{stats.get('min', 0):.6f}",
                f"{stats.get('max', 0):.6f}",
            ])

    gt = load_tum(traj_dir / "kitti_04_gt.txt")
    est = load_tum(traj_dir / "genz_icp_kitti_04.txt")

    # Associate by nearest timestamp for plotting
    idx = np.searchsorted(gt[:, 0], est[:, 0])
    idx = np.clip(idx, 0, len(gt) - 1)
    est_aligned = umeyama_align(est[:, 1:4], gt[idx, 1:4])

    # 2D XY Plot
    fig, ax = plt.subplots(figsize=(8, 6), dpi=150)
    ax.plot(gt[:, 1], gt[:, 2], "k--", linewidth=1.8, label="Ground Truth (KITTI 04)")
    ax.plot(est_aligned[:, 0], est_aligned[:, 1], "b-", linewidth=1.6, label="GenZ-ICP (aligned)")
    ax.scatter(gt[0, 1], gt[0, 2], c="green", s=60, zorder=5, label="Start")
    ax.scatter(gt[-1, 1], gt[-1, 2], c="red", s=60, zorder=5, label="End")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_title("GenZ-ICP vs. Ground Truth — KITTI Seq. 04 (2D Top-Down)")
    ax.axis("equal")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend()
    fig.tight_layout()
    fig.savefig(plots_dir / "trajectory_2d_kitti_04.png")
    plt.close(fig)

    # 3D XYZ Plot
    fig = plt.figure(figsize=(9, 6), dpi=150)
    ax3 = fig.add_subplot(111, projection="3d")
    ax3.plot(gt[:, 1], gt[:, 2], gt[:, 3], "k--", linewidth=1.6, label="Ground Truth")
    ax3.plot(est_aligned[:, 0], est_aligned[:, 1], est_aligned[:, 2], "b-", linewidth=1.5, label="GenZ-ICP (aligned)")
    ax3.set_xlabel("X [m]")
    ax3.set_ylabel("Y [m]")
    ax3.set_zlabel("Z [m]")
    ax3.set_title("GenZ-ICP vs. Ground Truth — KITTI Seq. 04 (3D)")
    ax3.legend()
    fig.tight_layout()
    fig.savefig(plots_dir / "trajectory_3d_kitti_04.png")
    plt.close(fig)

    print("Saved summary.json, summary.csv, trajectory_2d_kitti_04.png, trajectory_3d_kitti_04.png")


if __name__ == "__main__":
    main()
