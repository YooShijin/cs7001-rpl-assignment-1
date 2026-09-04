#!/usr/bin/env python3
"""
Generate all report figures for Tasks 6 and 7.

Usage (run from inside the container):
  cd /home/ros/ws/cs7001-rpl-assignment-1/src/ekf_assignment

  # Task 6 figures only (intact run):
  python3 scripts/plot_report.py --dataset data/live_run.p --task 6 \
      --out ../../submission/figures

  # Task 7 figures (intact + degraded comparison):
  python3 scripts/plot_report.py --dataset data/live_run.p --task 7 \
      --out ../../submission/figures
"""

import argparse
import os
import sys
import pickle
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)

ROOM_F_IDS = [7, 11, 16]

C = {
    "gt":    "#16a34a",
    "ekf":   "#2563eb",
    "dr":    "#dc2626",
    "mark":  "#374151",
    "corr":  "#059669",
    "deg":   "#d97706",
    "uncert":"#7c3aed",
    "bg":    "#f8fafc",
    "grid":  "#e2e8f0",
}

LABEL_KW = dict(fontsize=11)
TITLE_KW = dict(fontsize=12, fontweight="bold")
LEG_KW   = dict(fontsize=9, framealpha=0.92, edgecolor="#cbd5e1")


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


def run_ekf(dataset, blocked_ids=None):
    from ekf_localization import (
        inverse_motion_model, ekf_predict, ekf_correct,
        init_params, FLAG_SENSOR_FAILURE, FLAG_TIME_MISSMATCH,
        INNOVATION_GATE, get_timesteps,
    )
    blocked = set(int(i) for i in blocked_ids) if blocked_ids else set()
    mu, S, R, Q = init_params()
    mu = np.asarray(dataset["gt"][0], dtype=float).copy()
    M  = dataset["M"]
    ts = get_timesteps(1, None, len(dataset["odom"]))
    poses, traces, corrected_flags = [mu.copy()], [], []

    for now, prev, sensor_t in zip(ts[1:], ts[:-1], ts[1:]):
        u = inverse_motion_model(dataset["odom"][prev], dataset["odom"][now])
        mu, S = ekf_predict(mu, S, u, R)
        corrected = False
        if sensor_t not in (FLAG_SENSOR_FAILURE, FLAG_TIME_MISSMATCH):
            z = np.asarray(dataset["z"][sensor_t])
            if z.size > 0 and z.ndim == 2:
                if blocked:
                    cols = [k for k in range(z.shape[1])
                            if int(z[2, k]) not in blocked]
                    z = z[:, cols] if cols else np.empty((3, 0))
                if z.size > 0:
                    mu, S = ekf_correct(mu, S, z, Q, M, INNOVATION_GATE)
                    corrected = True
        poses.append(mu.copy())
        traces.append(np.trace(S))
        corrected_flags.append(float(corrected))
    return np.array(poses), np.array(traces), np.array(corrected_flags)


def dist_axis(gt):
    return np.cumsum(
        np.hypot(np.diff(gt[:, 0], prepend=gt[0, 0]),
                 np.diff(gt[:, 1], prepend=gt[0, 1])))


def style_ax(ax):
    ax.set_facecolor(C["bg"])
    ax.grid(True, color=C["grid"], linewidth=1.1, zorder=0)
    for spine in ax.spines.values():
        spine.set_edgecolor("#cbd5e1")


def save(fig, path, out_dir, name):
    p = os.path.join(out_dir, name)
    fig.savefig(p, dpi=140, bbox_inches="tight")
    print(f"  saved  {name}")
    plt.close(fig)


def plot_task6(dataset, out_dir):
    gt   = np.asarray(dataset["gt"])
    M    = np.asarray(dataset["M"])
    dr   = dead_reckoning(dataset)
    ekf, trace_S, corrected = run_ekf(dataset)
    n    = min(len(gt), len(ekf), len(dr))
    gt, ekf, dr = gt[:n], ekf[:n], dr[:n]
    dist = dist_axis(gt)

    err_ekf = np.hypot(ekf[:, 0]-gt[:, 0], ekf[:, 1]-gt[:, 1])
    err_dr  = np.hypot(dr[:, 0]-gt[:, 0],  dr[:, 1]-gt[:, 1])
    err_yaw_ekf = np.degrees(np.abs(wrapToPi(ekf[:, 2]-gt[:, 2])))
    err_yaw_dr  = np.degrees(np.abs(wrapToPi(dr[:, 2] -gt[:, 2])))
    n_tr = min(len(trace_S), n-1)

    print(f"\n=== Task 6 Summary ===")
    print(f"  EKF position : mean {err_ekf.mean():.3f} m  "
          f"median {np.median(err_ekf):.3f} m  max {err_ekf.max():.3f} m")
    print(f"  EKF heading  : mean {err_yaw_ekf.mean():.2f} deg  "
          f"max {err_yaw_ekf.max():.2f} deg")
    print(f"  Dead reckoning position: mean {err_dr.mean():.3f} m  "
          f"max {err_dr.max():.3f} m")
    print(f"  Filter is {err_dr.mean()/max(err_ekf.mean(),1e-9):.0f}x better "
          f"in position, "
          f"{err_yaw_dr.mean()/max(err_yaw_ekf.mean(),1e-9):.0f}x in heading")

    # FIG 1: trajectory side by side
    fig, (ax_ekf, ax_dr) = plt.subplots(1, 2, figsize=(16, 6.5),
                                         constrained_layout=True)
    fig.suptitle(
        f"EKF Localization vs Dead Reckoning   "
        f"({dist[-1]:.1f} m driven, "
        f"EKF mean error {err_ekf.mean():.3f} m)",
        **TITLE_KW)

    for ax, traj, color, lab, err in [
        (ax_ekf, ekf, C["ekf"],
         f"EKF estimate  (mean {err_ekf.mean():.3f} m)", err_ekf),
        (ax_dr,  dr,  C["dr"],
         f"Dead reckoning  (mean {err_dr.mean():.3f} m)", err_dr)]:
        style_ax(ax)
        ax.plot(gt[:, 0], gt[:, 1], color=C["gt"], lw=2.2,
                label="Ground truth", zorder=3)
        ax.plot(traj[:, 0], traj[:, 1], color=color, lw=1.5,
                alpha=0.88, label=lab, zorder=2)
        ax.scatter(M[:, 0], M[:, 1], s=55, c=C["mark"],
                   marker="^", zorder=4, label="ArUco markers")
        ax.plot(gt[0, 0], gt[0, 1], "ko", ms=9, zorder=5, label="Start")
        ax.set_xlabel("x [m]", **LABEL_KW)
        ax.set_ylabel("y [m]", **LABEL_KW)
        ax.set_aspect("equal")
        ax.legend(**LEG_KW)

    ax_ekf.set_title("EKF estimate vs Ground Truth", **TITLE_KW)
    ax_dr.set_title("Dead Reckoning vs Ground Truth", **TITLE_KW)
    save(fig, None, out_dir, "fig1_trajectory_task6.png")

    # FIG 2: position and heading error over distance
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13, 8),
                                    constrained_layout=True, sharex=True)
    fig.suptitle("Position and Heading Error vs Distance Travelled", **TITLE_KW)

    style_ax(ax1)
    ax1.fill_between(dist, err_ekf, alpha=0.15, color=C["ekf"])
    ax1.plot(dist, err_ekf, color=C["ekf"], lw=1.8,
             label=f"EKF  mean={err_ekf.mean():.3f} m  "
                   f"median={np.median(err_ekf):.3f} m  "
                   f"max={err_ekf.max():.3f} m")
    ax1.fill_between(dist, err_dr, alpha=0.12, color=C["dr"])
    ax1.plot(dist, err_dr, color=C["dr"], lw=1.8, ls="--",
             label=f"Dead reckoning  mean={err_dr.mean():.3f} m  "
                   f"max={err_dr.max():.3f} m")
    ax1.set_ylabel("Position error [m]", **LABEL_KW)
    ax1.legend(**LEG_KW)
    ax1.set_xlim(0, dist[-1])

    style_ax(ax2)
    ax2.fill_between(dist, err_yaw_ekf, alpha=0.15, color=C["ekf"])
    ax2.plot(dist, err_yaw_ekf, color=C["ekf"], lw=1.8,
             label=f"EKF  mean={err_yaw_ekf.mean():.2f} deg  "
                   f"max={err_yaw_ekf.max():.2f} deg")
    ax2.fill_between(dist, err_yaw_dr, alpha=0.12, color=C["dr"])
    ax2.plot(dist, err_yaw_dr, color=C["dr"], lw=1.8, ls="--",
             label=f"Dead reckoning  mean={err_yaw_dr.mean():.2f} deg  "
                   f"max={err_yaw_dr.max():.2f} deg")
    ax2.set_ylabel("Heading error [deg]", **LABEL_KW)
    ax2.set_xlabel("Distance driven [m]", **LABEL_KW)
    ax2.legend(**LEG_KW)
    save(fig, None, out_dir, "fig2_errors_task6.png")

    # FIG 3: filter uncertainty with correction markers
    sq_tr = np.sqrt(np.maximum(trace_S[:n_tr], 0))
    corr_idx = np.where(corrected[:n_tr] > 0.5)[0]

    fig, ax = plt.subplots(figsize=(13, 4.5), constrained_layout=True)
    style_ax(ax)
    ax.fill_between(dist[1:n_tr+1], sq_tr, alpha=0.18, color=C["uncert"])
    ax.plot(dist[1:n_tr+1], sq_tr, color=C["uncert"], lw=1.8,
            label="sqrt(trace(S))  filter uncertainty")
    if len(corr_idx):
        ax.scatter(dist[1:n_tr+1][corr_idx], sq_tr[corr_idx],
                   s=18, c=C["corr"], zorder=4,
                   label="marker correction applied")
    ax.set_xlabel("Distance driven [m]", **LABEL_KW)
    ax.set_ylabel("sqrt(trace(S))", **LABEL_KW)
    ax.set_title(
        "Filter Uncertainty (Task 6): rises on predict, "
        "collapses when a marker corrects the estimate",
        **TITLE_KW)
    ax.legend(**LEG_KW)
    ax.set_xlim(0, dist[-1])
    save(fig, None, out_dir, "fig3_uncertainty_task6.png")

    print("Task 6 figures done.")


def plot_task7(dataset, out_dir):
    gt  = np.asarray(dataset["gt"])
    M   = np.asarray(dataset["M"])
    dr  = dead_reckoning(dataset)
    ekf_intact,   tr_intact,   corr_intact   = run_ekf(dataset)
    ekf_degraded, tr_degraded, corr_degraded = run_ekf(dataset, ROOM_F_IDS)

    n = min(len(gt), len(ekf_intact), len(ekf_degraded), len(dr))
    gt          = gt[:n]
    dr          = dr[:n]
    ekf_intact  = ekf_intact[:n]
    ekf_degraded= ekf_degraded[:n]
    dist        = dist_axis(gt)

    err_i = np.hypot(ekf_intact[:, 0]-gt[:, 0],   ekf_intact[:, 1]-gt[:, 1])
    err_d = np.hypot(ekf_degraded[:, 0]-gt[:, 0], ekf_degraded[:, 1]-gt[:, 1])
    gap   = err_d - err_i
    worst_k = int(np.argmax(gap))

    yaw_i = np.degrees(np.abs(wrapToPi(ekf_intact[:, 2]  -gt[:, 2])))
    yaw_d = np.degrees(np.abs(wrapToPi(ekf_degraded[:, 2]-gt[:, 2])))

    n_tr = min(len(tr_intact), len(tr_degraded), n-1)
    sq_i = np.sqrt(np.maximum(tr_intact[:n_tr],   0))
    sq_d = np.sqrt(np.maximum(tr_degraded[:n_tr], 0))
    corr_i_idx = np.where(corr_intact[:n_tr]   > 0.5)[0]
    corr_d_idx = np.where(corr_degraded[:n_tr] > 0.5)[0]

    print(f"\n=== Task 7 Summary ===")
    print(f"  intact   pos: mean {err_i.mean():.3f} m  max {err_i.max():.3f} m  "
          f"yaw mean {yaw_i.mean():.2f} deg")
    print(f"  degraded pos: mean {err_d.mean():.3f} m  max {err_d.max():.3f} m  "
          f"yaw mean {yaw_d.mean():.2f} deg")
    print(f"  degradation cost: pos +{err_d.mean()-err_i.mean():.3f} m mean  "
          f"peak {err_d.max():.3f} m")
    print(f"  worst divergence at step {worst_k}: "
          f"{err_d[worst_k]:.3f} m degraded vs {err_i[worst_k]:.3f} m intact "
          f"(+{gap[worst_k]:.3f} m)")

    # FIG 4: intact vs degraded position error
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13, 9),
                                    constrained_layout=True, sharex=True)
    fig.suptitle(
        "Task 7 -- Landmark Degradation: "
        "Room F markers (IDs 7, 11, 16) blocked",
        **TITLE_KW)

    style_ax(ax1)
    ax1.fill_between(dist, err_i, alpha=0.15, color=C["ekf"])
    ax1.plot(dist, err_i, color=C["ekf"], lw=1.8,
             label=f"EKF intact  mean={err_i.mean():.3f} m  "
                   f"max={err_i.max():.3f} m")
    ax1.fill_between(dist, err_d, alpha=0.15, color=C["dr"])
    ax1.plot(dist, err_d, color=C["dr"], lw=1.8, ls="--",
             label=f"EKF degraded  mean={err_d.mean():.3f} m  "
                   f"max={err_d.max():.3f} m")
    ax1.axvline(dist[worst_k], color="#dc2626", lw=1.2, ls=":",
                label=f"worst divergence step {worst_k} "
                      f"(+{gap[worst_k]:.2f} m)")
    ax1.set_ylabel("Position error [m]", **LABEL_KW)
    ax1.set_title("Position error: intact vs degraded run", **TITLE_KW)
    ax1.legend(**LEG_KW)
    ax1.set_xlim(0, dist[-1])

    style_ax(ax2)
    ax2.fill_between(dist, yaw_i, alpha=0.15, color=C["ekf"])
    ax2.plot(dist, yaw_i, color=C["ekf"], lw=1.8,
             label=f"EKF intact  mean={yaw_i.mean():.2f} deg  "
                   f"max={yaw_i.max():.2f} deg")
    ax2.fill_between(dist, yaw_d, alpha=0.15, color=C["dr"])
    ax2.plot(dist, yaw_d, color=C["dr"], lw=1.8, ls="--",
             label=f"EKF degraded  mean={yaw_d.mean():.2f} deg  "
                   f"max={yaw_d.max():.2f} deg")
    ax2.set_ylabel("Heading error [deg]", **LABEL_KW)
    ax2.set_xlabel("Distance driven [m]", **LABEL_KW)
    ax2.set_title("Heading error: intact vs degraded run", **TITLE_KW)
    ax2.legend(**LEG_KW)
    save(fig, None, out_dir, "fig4_degradation_errors_task7.png")

    # FIG 5: uncertainty comparison intact vs degraded
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13, 9),
                                    constrained_layout=True, sharex=True)
    fig.suptitle(
        "Task 7 -- Filter Uncertainty: "
        "Intact (top) vs Room F Degraded (bottom)",
        **TITLE_KW)

    style_ax(ax1)
    ax1.fill_between(dist[1:n_tr+1], sq_i, alpha=0.18, color=C["uncert"])
    ax1.plot(dist[1:n_tr+1], sq_i, color=C["uncert"], lw=1.8,
             label="sqrt(trace(S))  intact")
    if len(corr_i_idx):
        ax1.scatter(dist[1:n_tr+1][corr_i_idx], sq_i[corr_i_idx],
                    s=16, c=C["corr"], zorder=4,
                    label="correction applied")
    ax1.set_ylabel("sqrt(trace(S))", **LABEL_KW)
    ax1.set_title("Intact run: uncertainty stable throughout", **TITLE_KW)
    ax1.legend(**LEG_KW)
    ax1.set_xlim(0, dist[-1])

    style_ax(ax2)
    ax2.fill_between(dist[1:n_tr+1], sq_d, alpha=0.18, color=C["dr"])
    ax2.plot(dist[1:n_tr+1], sq_d, color=C["dr"], lw=1.8,
             label="sqrt(trace(S))  degraded (room F blocked)")
    if len(corr_d_idx):
        ax2.scatter(dist[1:n_tr+1][corr_d_idx], sq_d[corr_d_idx],
                    s=16, c=C["corr"], zorder=4,
                    label="correction applied")
    ax2.set_ylabel("sqrt(trace(S))", **LABEL_KW)
    ax2.set_xlabel("Distance driven [m]", **LABEL_KW)
    ax2.set_title(
        "Degraded run: uncertainty grows in room F blackout, "
        "collapses when first marker after F is seen",
        **TITLE_KW)
    ax2.legend(**LEG_KW)
    save(fig, None, out_dir, "fig5_uncertainty_task7.png")

    # FIG 6: trajectory comparison intact vs degraded
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 6.5),
                                    constrained_layout=True)
    fig.suptitle(
        "Task 7 -- Trajectory: Intact (left) vs Degraded (right)",
        **TITLE_KW)

    for ax, traj, color, lab in [
        (ax1, ekf_intact,   C["ekf"], "EKF intact"),
        (ax2, ekf_degraded, C["dr"],  "EKF degraded (room F blocked)")]:
        style_ax(ax)
        ax.plot(gt[:, 0], gt[:, 1], color=C["gt"], lw=2.2,
                label="Ground truth", zorder=3)
        ax.plot(traj[:, 0], traj[:, 1], color=color, lw=1.5,
                alpha=0.88, label=lab, zorder=2)
        ax.scatter(M[:, 0], M[:, 1], s=55, c=C["mark"],
                   marker="^", zorder=4, label="ArUco markers")
        block_pos = M[ROOM_F_IDS]
        ax.scatter(block_pos[:, 0], block_pos[:, 1], s=90,
                   c=C["dr"], marker="x", linewidths=2.5,
                   zorder=5, label="Blocked markers (room F)")
        ax.plot(gt[0, 0], gt[0, 1], "ko", ms=9, zorder=6, label="Start")
        ax.set_xlabel("x [m]", **LABEL_KW)
        ax.set_ylabel("y [m]", **LABEL_KW)
        ax.set_aspect("equal")
        ax.legend(**LEG_KW)

    ax1.set_title("Intact run", **TITLE_KW)
    ax2.set_title("Degraded run (room F blocked)", **TITLE_KW)
    save(fig, None, out_dir, "fig6_trajectory_task7.png")

    print("Task 7 figures done.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--task", type=int, choices=[6, 7], required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    dataset = load(args.dataset)

    if args.task == 6:
        plot_task6(dataset, args.out)
    else:
        plot_task7(dataset, args.out)


if __name__ == "__main__":
    main()
