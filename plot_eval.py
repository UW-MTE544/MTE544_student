import os
import argparse

import numpy as np
import matplotlib.pyplot as plt

import rclpy
from mapUtilities import mapManipulator
from utilities import FileReader, normalize_angles


# Plots for the evaluation:
#   python3 plot_eval.py              eval.csv (from eval_logger.py)
#   python3 plot_eval.py --pid        also the PID logs linear.csv and angular.csv
#   python3 plot_eval.py --save       write PNGs instead of opening windows
#
# Figure 1: the trajectories of the ground truth, the wheel odometry and the localization on the map
# Figure 2: the position and heading errors of the wheel odometry and the localization over time



def load(filename):
    headers, rows = FileReader(filename).read_file()
    data=np.array(rows)
    return {h: data[:, i] for i, h in enumerate(headers)}


# The wheel odometry starts at the spawn pose. To compare it fairly with the ground truth, the
# trajectory is moved so that its first sample sits exactly on the first ground truth sample:
# the rest is drift.
def align(x, y, th, x0, y0, th0):
    dth=th0 - th[0]
    c, s = np.cos(dth), np.sin(dth)
    dx, dy = x - x[0], y - y[0]
    return x0 + c * dx - s * dy, y0 + s * dx + c * dy, normalize_angles(th + dth)



def plot_errors(filename, save):

    d=load(filename)
    t=d["stamp"] - d["stamp"][0]
    ox, oy, oth = align(d["odom_x"], d["odom_y"], d["odom_th"], d["gt_x"][0], d["gt_y"][0], d["gt_th"][0])

    e_odom=np.hypot(ox - d["gt_x"], oy - d["gt_y"])
    e_loc=np.hypot(d["loc_x"] - d["gt_x"], d["loc_y"] - d["gt_y"])
    eth_odom=np.abs(normalize_angles(oth - d["gt_th"]))
    eth_loc=np.abs(normalize_angles(d["loc_th"] - d["gt_th"]))

    print(f"{len(t)} samples over {t[-1]:.1f} s")
    print(f"  localization position error: mean {e_loc.mean():.3f} m, max {e_loc.max():.3f} m, final {e_loc[-1]:.3f} m")
    print(f"  odometry     position error: mean {e_odom.mean():.3f} m, max {e_odom.max():.3f} m, final {e_odom[-1]:.3f} m")
    print(f"  localization heading error : mean {eth_loc.mean():.3f} rad, max {eth_loc.max():.3f} rad")
    print(f"  odometry     heading error : mean {eth_odom.mean():.3f} rad, max {eth_odom.max():.3f} rad")

    # trajectories on the map
    rclpy.init()                        # mapManipulator is a ROS node
    m_utilites=mapManipulator("arena.yaml")
    allObstacles=np.array(m_utilites.getAllObstacles())
    rclpy.try_shutdown()
    fig1, ax = plt.subplots(figsize=(8, 6.5))
    ax.plot(allObstacles[:, 0], allObstacles[:, 1], ".", color="0.4", ms=2)
    ax.plot(d["gt_x"], d["gt_y"], "k-", lw=2, label="ground truth")
    ax.plot(ox, oy, "C3--", lw=1.5, label="wheel odometry")
    ax.plot(d["loc_x"], d["loc_y"], "C0-", lw=1.2, label="localization")
    ax.plot(d["gt_x"][0], d["gt_y"][0], "go", label="start")
    ax.plot(d["gt_x"][-1], d["gt_y"][-1], "rx", ms=10, label="end")
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("Trajectories")
    ax.legend(loc="best")
    fig1.tight_layout()

    # errors over time
    fig2, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8, 6))
    ax1.plot(t, e_odom, "C3", label="wheel odometry")
    ax1.plot(t, e_loc, "C0", label="localization")
    ax1.set_ylabel("position error [m]")
    ax1.legend()
    ax1.grid(True)
    ax2.plot(t, eth_odom, "C3", label="wheel odometry")
    ax2.plot(t, eth_loc, "C0", label="localization")
    ax2.set_ylabel("|heading error| [rad]")
    ax2.set_xlabel("time [s]")
    ax2.grid(True)
    fig2.tight_layout()

    if save:
        fig1.savefig("trajectories.png", dpi=120)
        fig2.savefig("errors.png", dpi=120)
        print("saved trajectories.png, errors.png")



def plot_pid(save):

    files=[f for f in ("linear.csv", "angular.csv") if os.path.exists(f)]
    if not files:
        print("no PID logs found")
        return

    fig, axes = plt.subplots(len(files), 1, sharex=True, figsize=(8, 2.6 * len(files)))
    axes=np.atleast_1d(axes)
    t0=min(load(f)["stamp"][0] for f in files)

    for ax, f in zip(axes, files):
        d=load(f)
        t=(d["stamp"] - t0) / 1e9               # the PID logs stamps in nanoseconds
        for key in ("e", "e_dot", "e_int"):
            ax.plot(t, d[key], label=key)
        ax.set_title(f)
        ax.grid(True)
        ax.legend(loc="upper right")

    axes[-1].set_xlabel("time [s]")
    fig.tight_layout()
    if save:
        fig.savefig("pid.png", dpi=120)
        print("saved pid.png")



if __name__=="__main__":
    argParser=argparse.ArgumentParser(description="plots for the evaluation")
    argParser.add_argument("file", nargs="?", default="eval.csv")
    argParser.add_argument("--pid", action="store_true", help="also plot linear.csv and angular.csv")
    argParser.add_argument("--save", action="store_true", help="save PNGs instead of showing windows")
    args=argParser.parse_args()

    if args.save:
        plt.switch_backend("Agg")
    plot_errors(args.file, args.save)
    if args.pid:
        plot_pid(args.save)
    if not args.save:
        plt.show()
