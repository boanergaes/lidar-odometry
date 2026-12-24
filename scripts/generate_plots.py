#!/usr/bin/env python3
"""Extract evo JSON stats & error arrays to summary JSON/CSV and generate plots."""

import csv
import io
import json
from pathlib import Path
import zipfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_tum(path: Path) -> np.ndarray:
    return np.loadtxt(path, dtype=np.float64)


def extract_evo_zip(zip_path: Path) -> tuple[dict, np.ndarray, np.ndarray]:
    with zipfile.ZipFile(zip_path, "r") as zf:
        with zf.open("stats.json") as f:
            stats = json.load(f)
        err = np.load(io.BytesIO(zf.read("error_array.npy")))
        ts = np.load(io.BytesIO(zf.read("timestamps.npy")))
    return stats, err, ts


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


def plot_error_series(ts: np.ndarray, err: np.ndarray, stats: dict, title: str, ylabel: str, out_path: Path) -> None:
    t_rel = ts - ts[0]
    fig, ax = plt.subplots(figsize=(8, 4.5), dpi=150)
    ax.plot(t_rel, err, color="#1f77b4", linewidth=1.4, label="Error")
    ax.axhline(stats["rmse"], color="#d62728", linestyle="--", linewidth=1.4, label=f"RMSE = {stats['rmse']:.4f} m")
    ax.axhline(stats["mean"], color="#2ca02c", linestyle="-.", linewidth=1.3, label=f"Mean = {stats['mean']:.4f} m")
    ax.axhline(stats["median"], color="#ff7f0e", linestyle=":", linewidth=1.3, label=f"Median = {stats['median']:.4f} m")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel(ylabel)
    ax.set_title(title)
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend()
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def main() -> None:
    root = Path(__file__).resolve().parent.parent
    metrics_dir = root / "results" / "metrics"
    plots_dir = root / "results" / "plots"
    traj_dir = root / "results" / "trajectories"
    plots_dir.mkdir(parents=True, exist_ok=True)

    summary = {}
    configs = [
        ("ate_se3", "ape_kitti_04.zip", "Absolute Trajectory Error (ATE) — KITTI Seq. 04", "APE [m]", "ape_kitti_04.png"),
        ("rpe_10m", "rpe_10m_kitti_04.zip", "Relative Pose Error (RPE, 10 m) — KITTI Seq. 04", "RPE [m]", "rpe_10m_kitti_04.png"),
        ("rpe_10f", "rpe_10f_kitti_04.zip", "Relative Pose Error (RPE, 10 frames ≈ 1.0 s) — KITTI Seq. 04", "RPE [m]", "rpe_10f_kitti_04.png"),
    ]
    for name, fname, title, ylabel, plot_name in configs:
        zp = metrics_dir / fname
        if zp.exists():
            stats, err, ts = extract_evo_zip(zp)
            summary[name] = stats
            plot_error_series(ts, err, stats, title, ylabel, plots_dir / plot_name)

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

    # Multi-view (XY + Elevation Z vs Distance) plot (avoids apt/pip mpl_toolkits conflict)
    dist_gt = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(gt[:, 1:4], axis=0), axis=1))])
    dist_est = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(est_aligned, axis=0), axis=1))])
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 7), dpi=150)
    ax1.plot(gt[:, 1], gt[:, 2], "k--", linewidth=1.8, label="Ground Truth")
    ax1.plot(est_aligned[:, 0], est_aligned[:, 1], "b-", linewidth=1.5, label="GenZ-ICP (aligned)")
    ax1.set_xlabel("X [m]")
    ax1.set_ylabel("Y [m]")
    ax1.set_title("Trajectory Comparison — Plan View (XY) & Elevation Profile (Z)")
    ax1.axis("equal")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend()

    ax2.plot(dist_gt, gt[:, 3], "k--", linewidth=1.8, label="Ground Truth Z")
    ax2.plot(dist_est, est_aligned[:, 2], "b-", linewidth=1.5, label="GenZ-ICP Z (aligned)")
    ax2.set_xlabel("Path Distance [m]")
    ax2.set_ylabel("Z [m]")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend()
    fig.tight_layout()
    fig.savefig(plots_dir / "trajectory_xy_z_kitti_04.png")
    plt.close(fig)

    print("Saved summary.json, summary.csv, and all plots in results/plots/")


if __name__ == "__main__":
    main()
