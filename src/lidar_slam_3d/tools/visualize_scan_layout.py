"""
Visualisasi layout 4 Kinect + 5 laser scan sector di sekitar AGV (top-down).

Output: file PNG berisi 3 panel:
  1. FOV tiap kamera (Kinect v1, ~54° H, range 0.3-3.0 m)
  2. Sektor laser scan dari _SCAN_CONFIG (lidarslam_kinect.launch.py)
  3. Overlay keduanya untuk perbandingan langsung

Posisi & orientasi kamera diambil dari URDF (robot_description/urdf/robot.urdf.xacro).
Sektor scan diambil dari lidarslam_kinect.launch.py (_SCAN_CONFIG).

Usage:
  python3 visualize_scan_layout.py
  python3 visualize_scan_layout.py --output layout.png --range 3.5 --show
"""

import argparse
import math
import os

import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np


# ── URDF camera mounts (xyz, rpy radians) — match robot.urdf.xacro ───────────
CAMERAS = {
    "depan":    {"xyz": (0.17,   0.015, 0.640), "rpy": (-1.8152, -0.0087, -1.5621), "color": "tab:blue"},
    "belakang": {"xyz": (-0.19, -0.02,  0.670), "rpy": (-1.8587,  0.0087,  1.5795), "color": "tab:orange"},
    "kanan":    {"xyz": (0.02,  -0.32,  0.655), "rpy": (-1.9460, -0.0035,  3.1416), "color": "tab:green"},
    "kiri":     {"xyz": (-0.07,  0.305, 0.695), "rpy": (-1.8944, -0.0209,  0.0349), "color": "tab:red"},
}

KINECT_FOV_DEG = 54.0      # horizontal FOV Kinect v1
KINECT_MIN_R   = 0.3       # min depth (m)
KINECT_MAX_R   = 3.0       # max depth (m)

# Sektor laser scan dari lidarslam_kinect.launch.py _SCAN_CONFIG
SCAN_CONFIG = [
    ("scan1", -0.47,  0.47,  "depan"),
    ("scan2",  1.10,  2.04,  "kiri"),
    ("scan3", -2.04, -1.10,  "kanan"),
    ("scan4",  2.67,  3.14,  "belakang +y"),
    ("scan5", -3.14, -2.67,  "belakang -y"),
]
LASER_RANGE_MIN = 0.3
LASER_RANGE_MAX = 3.0   # disamakan dengan Kinect v1 max depth (kamera asli)

# Kotak robot (kira-kira; sesuaikan jika punya dimensi base_link presisi)
ROBOT_LENGTH_X = 0.60
ROBOT_WIDTH_Y  = 0.50


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF: R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr, sr = math.cos(roll),  math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw),   math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def camera_yaw_xy(rpy) -> float:
    """Yaw arah optical-axis (+Z di optical frame) diproyeksikan ke XY base_link."""
    R = rpy_to_matrix(*rpy)
    z_axis = R @ np.array([0.0, 0.0, 1.0])
    return math.atan2(z_axis[1], z_axis[0])


def draw_robot_and_cardinals(ax, view_range: float):
    ax.set_aspect("equal")
    ax.set_xlim(-view_range, view_range)
    ax.set_ylim(-view_range, view_range)
    ax.grid(True, alpha=0.3)
    ax.axhline(0, color="gray", linewidth=0.5)
    ax.axvline(0, color="gray", linewidth=0.5)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.add_patch(mpatches.Rectangle(
        (-ROBOT_LENGTH_X / 2, -ROBOT_WIDTH_Y / 2),
        ROBOT_LENGTH_X, ROBOT_WIDTH_Y,
        facecolor="lightgray", edgecolor="black", linewidth=1.5, zorder=4))
    ax.text(0, 0, "base_link", ha="center", va="center", fontsize=8, zorder=5)
    # Cardinal labels
    r = view_range * 0.92
    cardinals = [(r, 0, "+x\ndepan"), (-r, 0, "-x\nbelakang"),
                 (0, r, "+y\nkiri"), (0, -r, "-y\nkanan")]
    for x, y, txt in cardinals:
        ax.text(x, y, txt, ha="center", va="center", fontsize=8, color="dimgray")


def plot_camera_fov(ax, view_range: float):
    draw_robot_and_cardinals(ax, view_range)
    half_fov_deg = KINECT_FOV_DEG / 2.0
    for name, info in CAMERAS.items():
        cx, cy, _ = info["xyz"]
        yaw_deg = math.degrees(camera_yaw_xy(info["rpy"]))
        wedge = mpatches.Wedge(
            (cx, cy), KINECT_MAX_R,
            yaw_deg - half_fov_deg, yaw_deg + half_fov_deg,
            width=KINECT_MAX_R - KINECT_MIN_R,
            facecolor=info["color"], alpha=0.30,
            edgecolor=info["color"], linewidth=1.5,
            label=f"{name}  yaw={yaw_deg:+.1f}°  FOV {KINECT_FOV_DEG:.0f}°")
        ax.add_patch(wedge)
        ax.plot(cx, cy, "o", color=info["color"], markersize=8, zorder=6)
        ax.annotate(name, (cx, cy), textcoords="offset points",
                    xytext=(7, 7), fontsize=9, fontweight="bold",
                    color=info["color"])
        # Inner radius marker — tegaskan batas min depth Kinect
        ax.add_patch(mpatches.Circle(
            (cx, cy), KINECT_MIN_R,
            facecolor="none", edgecolor=info["color"],
            linewidth=1.0, linestyle=":", zorder=5))
    ax.set_title(f"Kamera FOV (Kinect v1, range {KINECT_MIN_R:.1f}-{KINECT_MAX_R:.1f} m)")
    ax.legend(loc="lower left", fontsize=7)


def plot_laser_sectors(ax, view_range: float):
    draw_robot_and_cardinals(ax, view_range)
    cmap = plt.cm.tab10(np.linspace(0, 1, len(SCAN_CONFIG)))
    for (topic, amin, amax, label), color in zip(SCAN_CONFIG, cmap):
        wedge = mpatches.Wedge(
            (0, 0), LASER_RANGE_MAX,
            math.degrees(amin), math.degrees(amax),
            width=LASER_RANGE_MAX - LASER_RANGE_MIN,
            facecolor=color, alpha=0.35, edgecolor=color, linewidth=1.5,
            label=f"{topic}  {math.degrees(amin):+.0f}°..{math.degrees(amax):+.0f}°  ({label})")
        ax.add_patch(wedge)
    # Inner radius marker — tegaskan batas min laser scan
    ax.add_patch(mpatches.Circle(
        (0, 0), LASER_RANGE_MIN,
        facecolor="white", edgecolor="red",
        linewidth=1.5, linestyle="--", zorder=5,
        label=f"min range = {LASER_RANGE_MIN:.1f} m"))
    # Camera markers
    for name, info in CAMERAS.items():
        cx, cy, _ = info["xyz"]
        ax.plot(cx, cy, "o", color="black", markersize=5, zorder=6)
        ax.annotate(name, (cx, cy), textcoords="offset points",
                    xytext=(5, 5), fontsize=7)
    ax.set_title(f"Laser scan sectors (range {LASER_RANGE_MIN:.1f}-{LASER_RANGE_MAX:.1f} m)")
    ax.legend(loc="lower left", fontsize=7)


def plot_overlay(ax, view_range: float):
    """FOV kamera (solid) + sektor scan (outline) di-overlay untuk komparasi."""
    draw_robot_and_cardinals(ax, view_range)
    # Camera FOV — solid, alpha rendah
    half_fov_deg = KINECT_FOV_DEG / 2.0
    for name, info in CAMERAS.items():
        cx, cy, _ = info["xyz"]
        yaw_deg = math.degrees(camera_yaw_xy(info["rpy"]))
        ax.add_patch(mpatches.Wedge(
            (cx, cy), KINECT_MAX_R,
            yaw_deg - half_fov_deg, yaw_deg + half_fov_deg,
            width=KINECT_MAX_R - KINECT_MIN_R,
            facecolor=info["color"], alpha=0.35,
            edgecolor=info["color"], linewidth=1.0))
        ax.plot(cx, cy, "o", color=info["color"], markersize=7, zorder=6)
    # Inner radius marker — laser min range
    ax.add_patch(mpatches.Circle(
        (0, 0), LASER_RANGE_MIN,
        facecolor="white", edgecolor="red",
        linewidth=1.2, linestyle="--", zorder=5))
    # Laser scan sectors — hanya outline
    for topic, amin, amax, _label in SCAN_CONFIG:
        ax.add_patch(mpatches.Wedge(
            (0, 0), LASER_RANGE_MAX,
            math.degrees(amin), math.degrees(amax),
            width=LASER_RANGE_MAX - LASER_RANGE_MIN,
            facecolor="none", edgecolor="black", linewidth=1.2,
            linestyle="--", zorder=3))
        # Label di tepi luar wedge
        amid = (amin + amax) / 2.0
        lx = (LASER_RANGE_MAX - 0.3) * math.cos(amid)
        ly = (LASER_RANGE_MAX - 0.3) * math.sin(amid)
        ax.annotate(topic, (lx, ly), ha="center", va="center", fontsize=8,
                    color="black", fontweight="bold",
                    bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="black", lw=0.5))
    ax.set_title("Overlay: FOV kamera (solid) + laser sectors (outline)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default="scan_layout.png", help="Output PNG path")
    parser.add_argument("--range", type=float, default=3.5, help="Plot half-range (m)")
    parser.add_argument("--show", action="store_true", help="Show figure interactively")
    args = parser.parse_args()

    fig, axes = plt.subplots(1, 3, figsize=(22, 8))
    plot_camera_fov(axes[0], args.range)
    plot_laser_sectors(axes[1], args.range)
    plot_overlay(axes[2], args.range)

    fig.suptitle(
        "Layout 4 Kinect + 5 LaserScan sectors — base_link frame "
        "(coverage gap ~32° di tiap diagonal)",
        fontsize=12)
    fig.tight_layout()
    fig.savefig(args.output, dpi=140, bbox_inches="tight")
    print(f"Saved: {os.path.abspath(args.output)}")
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
