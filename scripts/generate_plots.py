#!/usr/bin/env python3
"""Extract evo JSON stats & error arrays to summary JSON/CSV and generate plots for a run."""

import argparse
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
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-id", required=True, help="Run ID under results/runs/")
    args = parser.parse_args()
    run_id = args.run_id

    root = Path(__file__).resolve().parent.parent
    run_dir = root / "results" / "runs" / run_id
    metrics_dir = run_dir / "metrics"
    plots_dir = run_dir / "plots"
    traj_dir = run_dir / "trajectories"
    plots_dir.mkdir(parents=True, exist_ok=True)

    summary = {}
    configs = [
        ("ate_se3", f"ape_{run_id}.zip", f"Absolute Trajectory Error (ATE) — {run_id}", "APE [m]", f"ape_{run_id}.png"),
        ("rpe_10m", f"rpe_10m_{run_id}.zip", f"Relative Pose Error (RPE, 10 m) — {run_id}", "RPE [m]", f"rpe_10m_{run_id}.png"),
        ("rpe_10f", f"rpe_10f_{run_id}.zip", f"Relative Pose Error (RPE, 10 frames ≈ 1.0 s) — {run_id}", "RPE [m]", f"rpe_10f_{run_id}.png"),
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

    gt = load_tum(traj_dir / f"gt_{run_id}.txt")
    est = load_tum(traj_dir / f"est_{run_id}.txt")

    idx = np.searchsorted(gt[:, 0], est[:, 0])
    idx = np.clip(idx, 0, len(gt) - 1)
    est_aligned = umeyama_align(est[:, 1:4], gt[idx, 1:4])

    fig, ax = plt.subplots(figsize=(8, 6), dpi=150)
    ax.plot(gt[:, 1], gt[:, 2], "k--", linewidth=1.8, label="Ground Truth (KITTI 04)")
    ax.plot(est_aligned[:, 0], est_aligned[:, 1], "b-", linewidth=1.6, label=f"GenZ-ICP ({run_id})")
    ax.scatter(gt[0, 1], gt[0, 2], c="green", s=60, zorder=5, label="Start")
    ax.scatter(gt[-1, 1], gt[-1, 2], c="red", s=60, zorder=5, label="End")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_title(f"GenZ-ICP vs. Ground Truth — {run_id} (2D Top-Down)")
    ax.axis("equal")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend()
    fig.tight_layout()
    fig.savefig(plots_dir / f"trajectory_2d_{run_id}.png")
    plt.close(fig)

    dist_gt = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(gt[:, 1:4], axis=0), axis=1))])
    dist_est = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(est_aligned, axis=0), axis=1))])
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 7), dpi=150)
    ax1.plot(gt[:, 1], gt[:, 2], "k--", linewidth=1.8, label="Ground Truth")
    ax1.plot(est_aligned[:, 0], est_aligned[:, 1], "b-", linewidth=1.5, label="GenZ-ICP (aligned)")
    ax1.set_xlabel("X [m]")
    ax1.set_ylabel("Y [m]")
    ax1.set_title(f"Trajectory Comparison — {run_id} (XY & Z Profile)")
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
    fig.savefig(plots_dir / f"trajectory_xy_z_{run_id}.png")
    plt.close(fig)

    print(f"Saved summary.json, summary.csv, and plots in {plots_dir}")


if __name__ == "__main__":
    main()
