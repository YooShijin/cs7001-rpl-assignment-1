#!/usr/bin/env python3
"""
Better EKF visualization plots.
Run from inside the container:
  cd /home/ros/ws/cs7001-rpl-assignment-1/src/ekf_assignment
  python3 scripts/plot_results.py --dataset data/live_run.p --out ../../submission/figures
"""
import argparse
import os
import pickle
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec

HERE = os.path.dirname(os.path.realpath(__file__))


def wrapToPi(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def load(path):
    with open(path, "rb") as f:
        return pickle.load(f)


def dead_reckoning(dataset):
    o, gt = np.asarray(dataset["odom"]), np.asarray(dataset["gt"])
    th0 = gt[0, 2] - o[0, 2]
    c, s = np.cos(th0), np.sin(th0)
    R = np.array([[c, -s], [s, c]])
    xy = (R @ (o[:, :2] - o[0, :2]).T).T + gt[0, :2]
    return np.column_stack([xy, wrapToPi(o[:, 2] + th0)])


def run_ekf(dataset):
    import sys
    sys.path.insert(0, HERE)
    from ekf_localization import (inverse_motion_model, ekf_predict,
                                   ekf_correct, init_params,
                                   FLAG_SENSOR_FAILURE, FLAG_TIME_MISSMATCH,
                                   INNOVATION_GATE, get_timesteps)
    mu, S, R, Q = init_params()
    mu = np.asarray(dataset["gt"][0], dtype=float).copy()
    M = dataset["M"]
    ts = get_timesteps(1, None, len(dataset["odom"]))
    trace_list, corrected_list = [], []
    ekf_poses = [mu.copy()]
    for now, prev, sensor_t in zip(ts[1:], ts[:-1], ts[1:]):
        u = inverse_motion_model(dataset["odom"][prev], dataset["odom"][now])
        mu, S = ekf_predict(mu, S, u, R)
        corrected = False
        if sensor_t != FLAG_SENSOR_FAILURE and sensor_t != FLAG_TIME_MISSMATCH:
            z = dataset["z"][sensor_t]
            if np.size(z) > 0:
                mu, S = ekf_correct(mu, S, z, Q, M, INNOVATION_GATE)
                corrected = True
        ekf_poses.append(mu.copy())
        trace_list.append(np.trace(S))
        corrected_list.append(float(corrected))
    return np.array(ekf_poses), np.array(trace_list), np.array(corrected_list)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)

    dataset = load(args.dataset)
    gt = np.asarray(dataset["gt"])
    M = np.asarray(dataset["M"])
    dr = dead_reckoning(dataset)
    ekf, trace_S, corrected = run_ekf(dataset)

    n = min(len(gt), len(ekf), len(dr))
    gt, ekf, dr = gt[:n], ekf[:n], dr[:n]

    dist = np.cumsum(np.hypot(np.diff(gt[:, 0], prepend=gt[0, 0]),
                              np.diff(gt[:, 1], prepend=gt[0, 1])))

    err_ekf = np.hypot(ekf[:, 0] - gt[:, 0], ekf[:, 1] - gt[:, 1])
    err_dr  = np.hypot(dr[:, 0] - gt[:, 0],  dr[:, 1] - gt[:, 1])
    err_yaw = np.degrees(np.abs(wrapToPi(ekf[:, 2] - gt[:, 2])))

    COLORS = {"gt": "#16a34a", "ekf": "#2563eb",
               "dr": "#dc2626", "mark": "#374151", "corr": "#059669"}

    # FIGURE 1: Side-by-side trajectory
    fig, axes = plt.subplots(1, 2, figsize=(16, 7))
    fig.suptitle(
        f"EKF Localization   |   mean position error {err_ekf.mean():.3f} m   "
        f"|   {dist[-1]:.1f} m driven",
        fontsize=13, fontweight="bold")

    for ax, title, show_dr in zip(
            axes,
            ["EKF estimate vs Ground Truth",
             "Dead Reckoning vs Ground Truth"],
            [False, True]):
        ax.set_facecolor("#f8fafc")
        ax.grid(True, color="white", linewidth=1.2, zorder=0)
        ax.plot(gt[:, 0], gt[:, 1], color=COLORS["gt"],
                lw=2.2, label="Ground truth", zorder=3)
        if show_dr:
            ax.plot(dr[:, 0], dr[:, 1], color=COLORS["dr"],
                    lw=1.5, ls="--", alpha=0.85,
                    label=f"Dead reckoning (mean {err_dr.mean():.2f} m)", zorder=2)
        else:
            ax.plot(ekf[:, 0], ekf[:, 1], color=COLORS["ekf"],
                    lw=1.5, alpha=0.9,
                    label=f"EKF estimate (mean {err_ekf.mean():.3f} m)", zorder=2)
        ax.scatter(M[:, 0], M[:, 1], s=50, c=COLORS["mark"],
                   marker="^", zorder=4, label="ArUco markers")
        ax.plot(gt[0, 0], gt[0, 1], "ko", ms=9, zorder=5, label="Start")
        ax.set_xlabel("x [m]", fontsize=11)
        ax.set_ylabel("y [m]", fontsize=11)
        ax.set_title(title, fontsize=11, fontweight="bold")
        ax.legend(loc="upper right", fontsize=9, framealpha=0.9)
        ax.set_aspect("equal")

    plt.tight_layout()
    p1 = os.path.join(args.out, "trajectory_comparison.png")
    fig.savefig(p1, dpi=130, bbox_inches="tight")
    print(f"saved {p1}")
    plt.close()

    # FIGURE 2: Error + uncertainty diagnostics
    fig = plt.figure(figsize=(14, 10))
    gs = gridspec.GridSpec(3, 1, hspace=0.42)

    ax1 = fig.add_subplot(gs[0])
    ax1.set_facecolor("#f8fafc")
    ax1.grid(True, color="white", linewidth=1.2, zorder=0)
    ax1.fill_between(dist, err_ekf, alpha=0.2, color=COLORS["ekf"])
    ax1.plot(dist, err_ekf, color=COLORS["ekf"], lw=1.6,
             label=f"EKF  (mean {err_ekf.mean():.3f} m, max {err_ekf.max():.2f} m)")
    ax1.fill_between(dist, err_dr, alpha=0.15, color=COLORS["dr"])
    ax1.plot(dist, err_dr, color=COLORS["dr"], lw=1.6, ls="--",
             label=f"Dead reckoning  (mean {err_dr.mean():.3f} m)")
    ax1.set_ylabel("Position error [m]", fontsize=11)
    ax1.set_title("Position error vs distance travelled", fontsize=11, fontweight="bold")
    ax1.legend(fontsize=9, framealpha=0.9)
    ax1.set_xlim(0, dist[-1])

    ax2 = fig.add_subplot(gs[1])
    ax2.set_facecolor("#f8fafc")
    ax2.grid(True, color="white", linewidth=1.2, zorder=0)
    ax2.fill_between(dist, err_yaw, alpha=0.2, color=COLORS["ekf"])
    ax2.plot(dist, err_yaw, color=COLORS["ekf"], lw=1.6,
             label=f"EKF  (mean {err_yaw.mean():.2f} deg, max {err_yaw.max():.1f} deg)")
    ax2.set_ylabel("Heading error [deg]", fontsize=11)
    ax2.set_title("Heading error vs distance travelled", fontsize=11, fontweight="bold")
    ax2.legend(fontsize=9, framealpha=0.9)
    ax2.set_xlim(0, dist[-1])

    n_tr = min(len(trace_S), n - 1)
    sq_tr = np.sqrt(np.maximum(trace_S[:n_tr], 0))
    ax3 = fig.add_subplot(gs[2])
    ax3.set_facecolor("#f8fafc")
    ax3.grid(True, color="white", linewidth=1.2, zorder=0)
    ax3.fill_between(dist[1:n_tr+1], sq_tr, alpha=0.2, color=COLORS["mark"])
    ax3.plot(dist[1:n_tr+1], sq_tr, color=COLORS["mark"], lw=1.6,
             label="sqrt(trace(S))  filter uncertainty")
    corr_idx = np.where(corrected[:n_tr] > 0.5)[0]
    if len(corr_idx):
        ax3.scatter(dist[1:n_tr+1][corr_idx], sq_tr[corr_idx],
                    s=14, c=COLORS["corr"], zorder=3,
                    label="correction applied (marker seen)")
    ax3.set_ylabel("sqrt(trace(S))", fontsize=11)
    ax3.set_xlabel("Distance driven [m]", fontsize=11)
    ax3.set_title(
        "Filter uncertainty  (rises on predict, collapses on correct)",
        fontsize=11, fontweight="bold")
    ax3.legend(fontsize=9, framealpha=0.9)
    ax3.set_xlim(0, dist[-1])

    fig.suptitle("EKF Diagnostics", fontsize=13, fontweight="bold")
    p2 = os.path.join(args.out, "ekf_diagnostics.png")
    fig.savefig(p2, dpi=130, bbox_inches="tight")
    print(f"saved {p2}")
    plt.close()

    ratio_pos = err_dr.mean() / max(err_ekf.mean(), 1e-9)
    err_yaw_dr = np.degrees(np.abs(wrapToPi(dr[:, 2] - gt[:, 2])))
    ratio_yaw = err_yaw_dr.mean() / max(err_yaw.mean(), 1e-9)
    print(f"\n=== Summary ===")
    print(f"  EKF  position : mean {err_ekf.mean():.3f} m  "
          f"median {np.median(err_ekf):.3f} m  max {err_ekf.max():.3f} m")
    print(f"  EKF  heading  : mean {err_yaw.mean():.2f} deg  "
          f"max {err_yaw.max():.2f} deg")
    print(f"  Dead reckoning: mean {err_dr.mean():.3f} m  "
          f"{err_yaw_dr.mean():.2f} deg")
    print(f"  Filter is {ratio_pos:.0f}x better in position, "
          f"{ratio_yaw:.0f}x in heading")


if __name__ == "__main__":
    main()
