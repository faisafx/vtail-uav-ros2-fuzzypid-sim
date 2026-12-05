"""Render a 3-panel visual sanity check of converted ROS REP-103 binary STLs (CG-centered, meters) with deflected ruddervators."""

import math
import os
import struct
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ROS_DIR = r"C:\VTail_ROS2_Gazebo_FuzzyPID\ros2_ws\src\vtail_description\meshes\ros"
OUT_PNG = r"C:\VTail_ROS2_Gazebo_FuzzyPID\scripts\verify_ros_stl_assembly.png"


def read_bin_stl(path):
    with open(path, "rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        raw = f.read(n * 50)
    arr = np.frombuffer(raw, dtype=np.uint8).reshape(n, 50)
    return np.frombuffer(arr[:, 12:48].tobytes(), dtype="<f4").reshape(n, 3, 3).astype(np.float64)


def transform_rpy_xyz(tris, rpy, xyz):
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    R = Rz @ Ry @ Rx
    return (tris @ R.T) + np.array(xyz, dtype=np.float64)


def add_tris(ax, tris, color, alpha=0.95, stride=1):
    t = tris[::stride]
    col = Poly3DCollection(t, facecolors=color, edgecolors="none", alpha=alpha)
    ax.add_collection3d(col)


def main():
    fuse = read_bin_stl(os.path.join(ROS_DIR, "fuselage_grey.stl"))
    canopy = read_bin_stl(os.path.join(ROS_DIR, "canopy_dark.stl"))
    aero = read_bin_stl(os.path.join(ROS_DIR, "aero_orange.stl"))
    rud = read_bin_stl(os.path.join(ROS_DIR, "ruddervator_hinge.stl"))
    prop = read_bin_stl(os.path.join(ROS_DIR, "propeller_pusher.stl"))

    # Deflect +22 deg Pitch UP test: q_L = +22 deg, q_R = -22 deg
    ql = math.radians(22.0)
    qr = math.radians(-22.0)
    rud_l = transform_rpy_xyz(transform_rpy_xyz(rud, (0, ql, 0), (0, 0, 0)), (math.radians(40.0), 0, 0), (-0.585, 0, 0))
    rud_r = transform_rpy_xyz(transform_rpy_xyz(rud, (0, qr, 0), (0, 0, 0)), (math.radians(140.0), 0, 0), (-0.585, 0, 0))
    prop_t = transform_rpy_xyz(prop, (math.radians(30.0), 0, 0), (-0.6785, 0, 0))

    fig = plt.figure(figsize=(12, 4.5), dpi=180)
    views = [
        (1, "Isometric Full V-Tail (+22° Pitch-Up Ruddervators)", 24, -135, (-0.75, 0.55), (-0.72, 0.72), (-0.30, 0.35)),
        (2, "Rear-Left Close-Up: Hinged V-Tail + Pusher Prop", 18, -148, (-0.75, -0.40), (-0.24, 0.24), (-0.16, 0.22)),
        (3, "Side Profile (ROS +X Forward, +Z Up)", 0, -90, (-0.75, 0.52), (-0.72, 0.72), (-0.22, 0.25)),
    ]
    for idx, title, el, az, xlim, ylim, zlim in views:
        ax = fig.add_subplot(1, 3, idx, projection="3d")
        add_tris(ax, fuse, "#9aa0a6", stride=4 if idx != 2 else 2)
        add_tris(ax, canopy, "#20252d", stride=2)
        add_tris(ax, aero, "#f45b1e", stride=1)
        add_tris(ax, rud_l, "#2b59c3", stride=1)
        add_tris(ax, rud_r, "#2b59c3", stride=1)
        add_tris(ax, prop_t, "#181a1f", stride=1)
        ax.set_xlim(*xlim); ax.set_ylim(*ylim); ax.set_zlim(*zlim)
        ax.set_box_aspect([xlim[1]-xlim[0], ylim[1]-ylim[0], zlim[1]-zlim[0]])
        ax.view_init(elev=el, azim=az)
        ax.set_title(title, fontsize=9, fontweight="bold")
        ax.set_xlabel("X (m)"); ax.set_ylabel("Y (m)"); ax.set_zlabel("Z (m)")
    plt.tight_layout()
    plt.savefig(OUT_PNG, dpi=180)
    print("SAVED VERIFY PNG:", OUT_PNG)


if __name__ == "__main__":
    main()
