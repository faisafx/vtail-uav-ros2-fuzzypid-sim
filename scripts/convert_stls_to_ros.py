"""Convert raw SolidWorks binary STLs (mm, SW coords) into articulated ROS REP-103 binary STLs (m, CG-centered).

Coordinate mapping (pure proper rotation, det = +1):
  X_ros = -(X_sw - 470.0) * 0.001   (Nose = +X, Tail = -X, CG at X=0)
  Y_ros = +Z_sw * 0.001             (Port / Left = +Y, Starboard / Right = -Y)
  Z_ros = +Y_sw * 0.001             (Up = +Z)
"""

import math
import os
import struct
import numpy as np

ROOT = r"C:\VTail_ROS2_Gazebo_FuzzyPID"
RAW_DIR = os.path.join(ROOT, "ros2_ws", "src", "vtail_description", "meshes", "raw_sw")
ROS_DIR = os.path.join(ROOT, "ros2_ws", "src", "vtail_description", "meshes", "ros")
os.makedirs(ROS_DIR, exist_ok=True)


def read_bin_stl(path):
    with open(path, "rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        raw = f.read(n * 50)
    arr = np.frombuffer(raw, dtype=np.uint8).reshape(n, 50)
    tris = np.frombuffer(arr[:, 12:48].tobytes(), dtype="<f4").reshape(n, 3, 3).astype(np.float64)
    return tris


def write_bin_stl(path, tris):
    n = tris.shape[0]
    v0, v1, v2 = tris[:, 0, :], tris[:, 1, :], tris[:, 2, :]
    normals = np.cross(v1 - v0, v2 - v0)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, np.maximum(norms, 1e-12))

    out = np.zeros((n, 50), dtype=np.uint8)
    out[:, 0:12] = np.frombuffer(normals.astype("<f4").tobytes(), dtype=np.uint8).reshape(n, 12)
    out[:, 12:48] = np.frombuffer(tris.astype("<f4").tobytes(), dtype=np.uint8).reshape(n, 36)
    with open(path, "wb") as f:
        f.write(b"VTail Racing UAV ROS2 REP-103 Mesh".ljust(80, b" "))
        f.write(struct.pack("<I", n))
        f.write(out.tobytes())
    vmin = tris.reshape(-1, 3).min(axis=0)
    vmax = tris.reshape(-1, 3).max(axis=0)
    print(f"  [ROS-STL] {os.path.basename(path):28s} | tri={n:6d} | min={[round(float(x),4) for x in vmin]} max={[round(float(x),4) for x in vmax]}")


def sw_to_ros(tris, x_ref_mm=470.0):
    out = np.empty_like(tris)
    out[:, :, 0] = -(tris[:, :, 0] - x_ref_mm) * 0.001
    out[:, :, 1] = tris[:, :, 2] * 0.001
    out[:, :, 2] = tris[:, :, 1] * 0.001
    return out


def rot_x(tris, angle_rad):
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    R = np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)
    return tris @ R.T


def main():
    # 1. Fuselage grey body + fairing + firewall + stationary motor stator (X_sw <= 1149 mm)
    fuse_parts = [
        read_bin_stl(os.path.join(RAW_DIR, f"Fuselage_Seg{i}.stl")) for i in range(1, 7)
    ] + [
        read_bin_stl(os.path.join(RAW_DIR, "Wing_Body_Fairing.stl")),
        read_bin_stl(os.path.join(RAW_DIR, "Rear_Firewall.stl")),
    ]
    motor_all = read_bin_stl(os.path.join(RAW_DIR, "Motor_AT3525.stl"))
    cx = motor_all[:, :, 0].mean(axis=1)
    motor_stator = motor_all[cx <= 1148.5]
    motor_spinner_prop = motor_all[cx > 1148.5]
    fuse_all = np.concatenate(fuse_parts + [motor_stator], axis=0)
    write_bin_stl(os.path.join(ROS_DIR, "fuselage_grey.stl"), sw_to_ros(fuse_all, x_ref_mm=470.0))

    # 2. Canopy dark hatch
    canopy = read_bin_stl(os.path.join(RAW_DIR, "Fuselage_Canopy_Hatch.stl"))
    write_bin_stl(os.path.join(ROS_DIR, "canopy_dark.stl"), sw_to_ros(canopy, x_ref_mm=470.0))

    # 3. Main wing + Left & Right V-Tail stabilizers (racing orange)
    wing = sw_to_ros(read_bin_stl(os.path.join(RAW_DIR, "Wing_Main_RG15.stl")), x_ref_mm=470.0)
    stab_base = sw_to_ros(read_bin_stl(os.path.join(RAW_DIR, "VTail_Stab.stl")), x_ref_mm=470.0)
    stab_left = rot_x(stab_base, math.radians(+40.0))
    stab_right = rot_x(stab_base, math.radians(+140.0))
    aero_orange = np.concatenate([wing, stab_left, stab_right], axis=0)
    write_bin_stl(os.path.join(ROS_DIR, "aero_orange.stl"), aero_orange)

    # 4. Ruddervator centered directly at its hinge axis (X_sw = 1055.0 mm, Y=0, Z=0)
    rud = read_bin_stl(os.path.join(RAW_DIR, "VTail_Ruddervator.stl"))
    write_bin_stl(os.path.join(ROS_DIR, "ruddervator_hinge.stl"), sw_to_ros(rud, x_ref_mm=1055.0))

    # 5. Pusher Spinner + Prop blades centered at motor split X_sw = 1148.5 mm
    write_bin_stl(os.path.join(ROS_DIR, "propeller_pusher.stl"), sw_to_ros(motor_spinner_prop, x_ref_mm=1148.5))


if __name__ == "__main__":
    main()
