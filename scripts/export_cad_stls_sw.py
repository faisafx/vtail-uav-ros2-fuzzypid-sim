"""Export KRTI Rev3 V-Tail CAD parts from copied .SLDPRT files to binary STL in meshes/raw_sw/.

Run with:
    py -3.10 -m sw_toolkit exec C:/VTail_ROS2_Gazebo_FuzzyPID/scripts/export_cad_stls_sw.py --unit-system mm
"""

import os
import struct
import numpy as np

ROOT = r"C:\VTail_ROS2_Gazebo_FuzzyPID"
PARTS_DIR = os.path.join(ROOT, "cad_source", "parts")
RAW_STL_DIR = os.path.join(ROOT, "ros2_ws", "src", "vtail_description", "meshes", "raw_sw")
os.makedirs(RAW_STL_DIR, exist_ok=True)


def stl_bbox(path):
    with open(path, "rb") as f:
        hdr = f.read(80)
        n_tri = struct.unpack("<I", f.read(4))[0]
        raw = f.read(n_tri * 50)
    arr = np.frombuffer(raw, dtype=np.uint8).reshape(n_tri, 50)
    verts = np.frombuffer(arr[:, 12:48].tobytes(), dtype="<f4").reshape(-1, 3)
    return n_tri, verts.min(axis=0).tolist(), verts.max(axis=0).tolist()


def run(ctx):
    session, tk, units, sw_app = ctx["session"], ctx["toolkit"], ctx["units"], ctx["sw_app"]
    # Exact verified swconst STL enums:
    # swSTLBinaryFormat=69, swSTLShowInfoOnSave=70, swSTLDontTranslateToPositive=71,
    # swSTLPreview=191, swSTLQuality=78 (2=Fine), swExportStlUnits=211 (0=mm)
    sw_app.SetUserPreferenceToggle(69, True)
    sw_app.SetUserPreferenceToggle(70, False)
    sw_app.SetUserPreferenceToggle(71, True)
    sw_app.SetUserPreferenceToggle(191, False)
    sw_app.SetUserPreferenceIntegerValue(78, 2)
    sw_app.SetUserPreferenceIntegerValue(211, 0)

    parts = [
        ("Fuselage_Seg1_0_160.SLDPRT", "Fuselage_Seg1.stl"),
        ("Fuselage_Seg2_160_350.SLDPRT", "Fuselage_Seg2.stl"),
        ("Fuselage_Seg3_350_530.SLDPRT", "Fuselage_Seg3.stl"),
        ("Fuselage_Seg4_530_730.SLDPRT", "Fuselage_Seg4.stl"),
        ("Fuselage_Seg5_730_950.SLDPRT", "Fuselage_Seg5.stl"),
        ("Fuselage_Seg6_950_1100.SLDPRT", "Fuselage_Seg6.stl"),
        ("Fuselage_Canopy_Hatch.SLDPRT", "Fuselage_Canopy_Hatch.stl"),
        ("Wing_Main_RG15.SLDPRT", "Wing_Main_RG15.stl"),
        ("Wing_Body_Fairing.SLDPRT", "Wing_Body_Fairing.stl"),
        ("Rear_Firewall_AT3525_4mm.SLDPRT", "Rear_Firewall.stl"),
        ("Motor_TMotor_AT3525_Pusher.SLDPRT", "Motor_AT3525.stl"),
        ("VTail_Stab_NACA0009.SLDPRT", "VTail_Stab.stl"),
        ("VTail_Ruddervator_NACA0009.SLDPRT", "VTail_Ruddervator.stl"),
        ("Spar_VTail_OD5.SLDPRT", "Spar_VTail.stl"),
    ]

    results = []
    for prt_name, stl_name in parts:
        prt_path = os.path.join(PARTS_DIR, prt_name)
        stl_path = os.path.join(RAW_STL_DIR, stl_name)
        if os.path.exists(stl_path):
            os.remove(stl_path)
        doc = session.open_document(prt_path, read_only=True, silent=True)
        inspect = tk.InspectExportHelper(doc, units, app=sw_app)
        mass = inspect.get_mass_properties()
        inspect.export_file(stl_path)
        session.close_document(prt_path)
        n_tri, smin, smax = stl_bbox(stl_path)
        print(f"  [SW-STL] {stl_name:24s} | tri={n_tri:6d} | CAD X=[{mass.bbox_min_mm[0]:6.1f}..{mass.bbox_max_mm[0]:6.1f}] | STL min={[round(x,1) for x in smin]} max={[round(x,1) for x in smax]}")
        results.append({"stl": stl_name, "triangles": n_tri, "cad_min": mass.bbox_min_mm, "cad_max": mass.bbox_max_mm, "stl_min": smin, "stl_max": smax})
    return {"exported": len(results), "dir": RAW_STL_DIR}
