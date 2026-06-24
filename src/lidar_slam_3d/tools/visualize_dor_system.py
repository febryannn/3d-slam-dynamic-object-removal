"""
Visualisasi sistem Dynamic Object Removal (DOR) di lidar_slam_3d.

Menjelaskan secara visual rantai filter dari merged_cloud → laser scan → DOR
beserta semua crop box yang terlibat:

  Panel 1 — Pipeline flow         : alur data + filter di tiap tahap
  Panel 2 — Top-down (XY)         : kamera FOV, xy crop box cloud_merger,
                                    laser scan sectors, contoh DOR boxes
  Panel 3 — DOR mechanism (zoom)  : 1 ray dengan DOR box detail (geometri
                                    sesuai map_builder.cpp:130-153)
  Panel 4 — Side view (XZ)        : z passthrough cloud_merger, slice 2D
                                    laser scan, tinggi DOR box

Sumber konstanta:
  - CAMERAS, KINECT_FOV/MIN/MAX  : robot.urdf.xacro + Kinect v1 spec
  - SCAN_CONFIG, range, height   : lidarslam_kinect.launch.py
  - XY_CROP, Z_PASSTHROUGH       : cloud_merger args di launch
  - DOR_*                        : map_builder.cpp (apply_dor lambda)

Usage:
  python3 visualize_dor_system.py
  python3 visualize_dor_system.py --output dor.png --show
"""

import argparse
import math
import os

import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.transforms import Affine2D


# ── Konfigurasi (sinkron dengan launch/source) ───────────────────────────────
CAMERAS = {
    "depan":    {"xyz": (0.17,   0.015, 0.640), "rpy": (-1.8152, -0.0087, -1.5621)},
    "belakang": {"xyz": (-0.19, -0.02,  0.670), "rpy": (-1.8587,  0.0087,  1.5795)},
    "kanan":    {"xyz": (0.02,  -0.32,  0.655), "rpy": (-1.9460, -0.0035,  3.1416)},
    "kiri":     {"xyz": (-0.07,  0.305, 0.695), "rpy": (-1.8944, -0.0209,  0.0349)},
}
KINECT_FOV_DEG = 57.0
KINECT_MIN_R = 0.3
KINECT_MAX_R = 3.0

# cloud_merger crop (xy_radius=3.0 match laser range_max, z=0.10..2.0)
XY_CROP_R = 3.0
Z_CROP_MIN = 0.10
Z_CROP_MAX = 2.0

# pcd_to_laser slice 2D
LASER_HEIGHT_MIN = 0.10
LASER_HEIGHT_MAX = 0.80
LASER_RANGE_MIN = 0.3
LASER_RANGE_MAX = 3.0

# Sektor scan (lidarslam_kinect.launch.py _SCAN_CONFIG)
SCAN_CONFIG = [
    ("scan1", -0.50,  0.50,  "depan"),
    ("scan2",  1.07,  2.07,  "kiri"),
    ("scan3", -2.07, -1.07,  "kanan"),
    ("scan4",  2.64,  3.14,  "belakang +y"),
    ("scan5", -3.14, -2.64,  "belakang -y"),
]

# DOR box geometry (map_builder.cpp apply_dor)
DOR_SETBACK = 0.10        # r -= 0.1f → 10 cm sebelum endpoint
DOR_ANGULAR = 0.01745     # ~1° angular half-width per meter
DOR_Y_HALF_MIN = 0.03     # min half-width 3 cm
DOR_Z_MIN = 0.0
DOR_Z_MAX = 2.0

# Robot footprint (estimasi dari base_link)
ROBOT_LX = 0.60
ROBOT_LY = 0.50

# Robot pose (origin di plot, untuk DOR perhitungan)
POSE = (0.0, 0.0)


def rpy_to_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll),  math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw),   math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def camera_yaw(rpy):
    R = rpy_to_matrix(*rpy)
    z = R @ np.array([0.0, 0.0, 1.0])
    return math.atan2(z[1], z[0])


def add_robot_box(ax):
    ax.add_patch(mpatches.Rectangle(
        (-ROBOT_LX/2, -ROBOT_LY/2), ROBOT_LX, ROBOT_LY,
        facecolor="lightgray", edgecolor="black", linewidth=1.2, zorder=4))
    ax.text(0, 0, "base_link", ha="center", va="center", fontsize=7, zorder=5)


# ─── Panel 1: pipeline flow diagram ──────────────────────────────────────────
def plot_pipeline(ax):
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 10)
    ax.axis("off")
    ax.set_title("Pipeline data flow — DOR & crop box", fontsize=11, weight="bold")

    stages = [
        (5.0, 9.2, "4× Kinect v1\n(0.3–3.0 m, FOV 57°)", "#cce5ff"),
        (5.0, 7.8, "cloud_merger_node\n• PassThrough Z [0.10, 2.0]\n"
                   "• XY CropBox r = 3.0 m  ◀ NEW\n• SOR + VoxelGrid → /merged_cloud", "#d4edda"),
        (2.2, 6.0, "pcd_to_laser ×5\nslice z [0.10, 0.80]\nrange [0.3, 3.0]\n→ /scan1..5", "#fff3cd"),
        (7.8, 6.0, "scan_matcher (NDT)\nscan_max_range 3.0\n→ pose & submap", "#fff3cd"),
        (5.0, 4.0, "MapBuilder.update()\nbuild map_ (XYZI)", "#f8d7da"),
        (5.0, 2.2, "DOR (per scan ray)\nCropBox setNegative=true\n"
                   "panjang = R − 0.10 m\nlebar = R · 1° (min 3 cm)\nz = [0, 2.0]", "#f5c6cb"),
        (5.0, 0.5, "ndt_.setInputTarget(map_clean)", "#e2e3e5"),
    ]
    for x, y, txt, color in stages:
        box = mpatches.FancyBboxPatch(
            (x - 1.7, y - 0.55), 3.4, 1.1,
            boxstyle="round,pad=0.05", facecolor=color,
            edgecolor="black", linewidth=1.0)
        ax.add_patch(box)
        ax.text(x, y, txt, ha="center", va="center", fontsize=7.5)

    arrows = [
        (5.0, 8.65, 5.0, 8.35),
        (5.0, 7.25, 2.2, 6.55),
        (5.0, 7.25, 7.8, 6.55),
        (2.2, 5.45, 5.0, 4.55),
        (7.8, 5.45, 5.0, 4.55),
        (5.0, 3.45, 5.0, 2.75),
        (5.0, 1.65, 5.0, 1.05),
    ]
    for x1, y1, x2, y2 in arrows:
        ax.annotate("", xy=(x2, y2), xytext=(x1, y1),
                    arrowprops=dict(arrowstyle="->", color="black", lw=1.2))

    ax.text(5.0, -0.1,
            "Kalau XY crop OFF → point > 3 m masuk map tapi tidak bisa dihapus DOR\n"
            "(laser scan cap di 3 m) → ghost obstacle permanen.",
            ha="center", va="top", fontsize=7.5, color="darkred", style="italic")


# ─── Panel 2: top-down geometry overview ─────────────────────────────────────
def plot_geometry(ax, view_range=4.0):
    ax.set_aspect("equal")
    ax.set_xlim(-view_range, view_range)
    ax.set_ylim(-view_range, view_range)
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Top-down geometry (base_link XY)", fontsize=11, weight="bold")

    # XY crop box (cloud_merger)
    ax.add_patch(mpatches.Rectangle(
        (-XY_CROP_R, -XY_CROP_R), 2*XY_CROP_R, 2*XY_CROP_R,
        facecolor="none", edgecolor="green", linewidth=2.0,
        linestyle="-.", zorder=2,
        label=f"XY CropBox r = {XY_CROP_R:.1f} m (cloud_merger)"))

    # Camera FOVs
    half = KINECT_FOV_DEG / 2.0
    cam_colors = {"depan": "tab:blue", "belakang": "tab:orange",
                  "kanan": "tab:green", "kiri": "tab:red"}
    for name, info in CAMERAS.items():
        cx, cy, _ = info["xyz"]
        yaw_deg = math.degrees(camera_yaw(info["rpy"]))
        ax.add_patch(mpatches.Wedge(
            (cx, cy), KINECT_MAX_R,
            yaw_deg - half, yaw_deg + half,
            width=KINECT_MAX_R - KINECT_MIN_R,
            facecolor=cam_colors[name], alpha=0.18,
            edgecolor=cam_colors[name], linewidth=0.8, zorder=1))
        ax.plot(cx, cy, "o", color=cam_colors[name], markersize=6, zorder=5)
        ax.annotate(name, (cx, cy), textcoords="offset points",
                    xytext=(6, 6), fontsize=7, color=cam_colors[name],
                    weight="bold")

    # Laser scan sectors (annulus 0.3-3.0)
    for topic, amin, amax, _label in SCAN_CONFIG:
        ax.add_patch(mpatches.Wedge(
            (0, 0), LASER_RANGE_MAX,
            math.degrees(amin), math.degrees(amax),
            width=LASER_RANGE_MAX - LASER_RANGE_MIN,
            facecolor="dimgray", alpha=0.10,
            edgecolor="black", linewidth=0.7, linestyle="--", zorder=2))

    # Min range circle
    ax.add_patch(mpatches.Circle(
        (0, 0), LASER_RANGE_MIN, facecolor="white",
        edgecolor="red", linewidth=1.2, linestyle="--", zorder=3))

    # Contoh beberapa DOR box (untuk arah berbeda)
    sample_thetas = [0.0, 1.4, -1.4, 3.0]   # depan, kiri, kanan, belakang
    sample_R = 2.5  # range ke endpoint
    for th in sample_thetas:
        _draw_dor_box(ax, POSE, th, sample_R, color="purple", alpha=0.5)

    add_robot_box(ax)
    # Compose legend (DOR via custom handle karena drawn manual)
    handles, labels = ax.get_legend_handles_labels()
    handles.append(mpatches.Patch(facecolor="purple", alpha=0.5,
                                  edgecolor="purple"))
    labels.append("DOR CropBox (contoh, R=2.5 m)")
    ax.legend(handles, labels, loc="lower left", fontsize=7)


def _draw_dor_box(ax, pose, theta, R, color="purple", alpha=0.4, label=False):
    """Gambar DOR box di bidang XY (sesuai map_builder.cpp apply_dor)."""
    px, py = pose
    r = R - DOR_SETBACK
    if r <= 0:
        return
    midx = px + 0.5 * r * math.cos(theta)
    midy = py + 0.5 * r * math.sin(theta)
    y_half = max(r * DOR_ANGULAR, DOR_Y_HALF_MIN)

    # Rectangle local: x in [-r/2, r/2], y in [-y_half, y_half]
    rect = mpatches.Rectangle(
        (-0.5 * r, -y_half), r, 2 * y_half,
        facecolor=color, alpha=alpha,
        edgecolor=color, linewidth=1.0, zorder=3)
    t = Affine2D().rotate(theta).translate(midx, midy) + ax.transData
    rect.set_transform(t)
    ax.add_patch(rect)

    # Ray
    end = (px + R * math.cos(theta), py + R * math.sin(theta))
    ax.plot([px, end[0]], [py, end[1]],
            color=color, linewidth=0.6, linestyle=":", zorder=4)
    ax.plot(end[0], end[1], "x", color=color, markersize=6, zorder=5)


# ─── Panel 3: DOR mechanism detail ───────────────────────────────────────────
def plot_dor_detail(ax):
    ax.set_aspect("equal")
    ax.set_xlim(-0.5, 3.5)
    ax.set_ylim(-1.0, 1.0)
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("along-ray (m)")
    ax.set_ylabel("cross-ray (m)")
    ax.set_title("DOR CropBox geometri (1 ray, frame ray-aligned)",
                 fontsize=11, weight="bold")

    R = 2.8
    r = R - DOR_SETBACK
    y_half = max(r * DOR_ANGULAR, DOR_Y_HALF_MIN)

    # Robot pose marker
    ax.plot(0, 0, "o", color="black", markersize=8, zorder=5)
    ax.annotate("robot pose\n(0, 0)", (0, 0), textcoords="offset points",
                xytext=(-5, -25), fontsize=8, ha="center")

    # Endpoint of laser
    ax.plot(R, 0, "X", color="red", markersize=12, zorder=5)
    ax.annotate(f"laser endpoint\nR = {R:.1f} m", (R, 0),
                textcoords="offset points", xytext=(0, 22),
                fontsize=8, ha="center", color="red")

    # Full ray
    ax.plot([0, R], [0, 0], color="gray", linewidth=1.0, linestyle=":")

    # DOR box (centered at midpoint of ray, length=r, width=2*y_half)
    midx = 0.5 * r
    rect = mpatches.Rectangle(
        (midx - 0.5*r, -y_half), r, 2*y_half,
        facecolor="purple", alpha=0.35,
        edgecolor="purple", linewidth=1.5, zorder=3)
    ax.add_patch(rect)

    # Annotations
    ax.annotate("", xy=(r, -y_half - 0.15), xytext=(0, -y_half - 0.15),
                arrowprops=dict(arrowstyle="<->", color="purple"))
    ax.text(r/2, -y_half - 0.25,
            f"box length = r = R − {DOR_SETBACK:.2f} = {r:.2f} m",
            ha="center", fontsize=8, color="purple")

    ax.annotate("", xy=(r + 0.05, -y_half), xytext=(r + 0.05, y_half),
                arrowprops=dict(arrowstyle="<->", color="purple"))
    ax.text(r + 0.10, 0,
            f"width = 2·y_half\n= 2·max(R·1°, 3 cm)\n= {2*y_half*100:.1f} cm",
            ha="left", va="center", fontsize=8, color="purple")

    # Setback zone (between r and R)
    ax.axvspan(r, R, alpha=0.15, color="red")
    ax.text((r + R) / 2, 0.6,
            f"setback {DOR_SETBACK*100:.0f} cm\n(jangan hapus dinding)",
            ha="center", fontsize=7, color="darkred", style="italic")

    # Note
    ax.text(1.5, 0.85,
            "setNegative(true) → titik DI DALAM box ini DIHAPUS dari map.\n"
            "Box di-rotate theta = atan2(dy, dx) & translasi ke midpoint ray.",
            ha="center", fontsize=8,
            bbox=dict(boxstyle="round,pad=0.3", fc="lightyellow",
                      ec="black", lw=0.8))


# ─── Panel 4: side view (XZ) ─────────────────────────────────────────────────
def plot_side_view(ax, view_range=4.0):
    ax.set_aspect("equal")
    ax.set_xlim(-view_range, view_range)
    ax.set_ylim(-0.3, 2.6)
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("z (m)")
    ax.set_title("Side view XZ — z passthrough, scan slice, DOR box height",
                 fontsize=11, weight="bold")

    # Floor
    ax.axhspan(-0.3, 0.0, color="saddlebrown", alpha=0.15)
    ax.text(-view_range + 0.1, -0.15, "floor (z<0)", fontsize=7,
            color="saddlebrown", style="italic")

    # Z passthrough cloud_merger
    ax.add_patch(mpatches.Rectangle(
        (-view_range, Z_CROP_MIN), 2*view_range, Z_CROP_MAX - Z_CROP_MIN,
        facecolor="green", alpha=0.10, edgecolor="green",
        linewidth=1.2, linestyle="-.",
        label=f"cloud_merger z [{Z_CROP_MIN:.2f}, {Z_CROP_MAX:.1f}] m"))

    # Slice 2D laser scan
    ax.add_patch(mpatches.Rectangle(
        (-LASER_RANGE_MAX, LASER_HEIGHT_MIN), 2*LASER_RANGE_MAX,
        LASER_HEIGHT_MAX - LASER_HEIGHT_MIN,
        facecolor="orange", alpha=0.30, edgecolor="darkorange",
        linewidth=1.2,
        label=f"pcd_to_laser slice z [{LASER_HEIGHT_MIN:.2f}, {LASER_HEIGHT_MAX:.2f}] m"))

    # DOR box height
    ax.add_patch(mpatches.Rectangle(
        (-LASER_RANGE_MAX, DOR_Z_MIN), 2*LASER_RANGE_MAX, DOR_Z_MAX - DOR_Z_MIN,
        facecolor="none", edgecolor="purple", linewidth=1.2, linestyle="--",
        label=f"DOR box z [{DOR_Z_MIN:.1f}, {DOR_Z_MAX:.1f}] m"))

    # Robot
    ax.add_patch(mpatches.Rectangle(
        (-ROBOT_LX/2, 0.0), ROBOT_LX, 0.40,
        facecolor="lightgray", edgecolor="black", linewidth=1.0, zorder=4))
    ax.text(0, 0.20, "base", ha="center", va="center", fontsize=7, zorder=5)

    # Camera positions (markers)
    for name, info in CAMERAS.items():
        cx, _, cz = info["xyz"]
        ax.plot(cx, cz, "o", color="tab:blue", markersize=5, zorder=5)
        ax.annotate(name, (cx, cz), textcoords="offset points",
                    xytext=(4, 4), fontsize=6.5)

    ax.legend(loc="upper right", fontsize=7)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default="dor_system.png")
    parser.add_argument("--show", action="store_true")
    args = parser.parse_args()

    fig = plt.figure(figsize=(20, 13))
    gs = fig.add_gridspec(2, 2, hspace=0.28, wspace=0.18)
    ax1 = fig.add_subplot(gs[0, 0])
    ax2 = fig.add_subplot(gs[0, 1])
    ax3 = fig.add_subplot(gs[1, 0])
    ax4 = fig.add_subplot(gs[1, 1])

    plot_pipeline(ax1)
    plot_geometry(ax2)
    plot_dor_detail(ax3)
    plot_side_view(ax4)

    fig.suptitle(
        "Dynamic Object Removal (DOR) — crop box, kamera, dan laser scan",
        fontsize=14, weight="bold")
    fig.savefig(args.output, dpi=140, bbox_inches="tight")
    print(f"Saved: {os.path.abspath(args.output)}")
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
