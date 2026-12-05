"""Parametric geometry & airfoil math for KRTI Racing Plane REV 3 (PalkonJet-Style Continuous Smooth Taper):
  - Smooth uninterrupted teardrop taper from nose to tail (ZERO sudden neck-down / bottle-neck!)
  - Payload: 4x 250 ml Milk Boxes (38 W x 54 H x 131 L mm, 1.08 kg) arranged 2x2 TIGHT UPRIGHT
    (2 side-by-side touching: 77 W x 54 H mm x 2 rows = 264 mm total length, X = 212..476 mm!)
  - Sharp tapered tail (X = 1100 mm, D = 44 mm) — EXACT mount for Pusher T-Motor AT3525 (OD 43 mm)
  - Clean single-deck internal 3 mm plywood tray (unobstructed top payload loading!):
    LiPo 6S nose counterweight (X=102..208) -> 4x Milk 2x2 (X=212..476) -> Pixhawk 6C (X=486..571) -> ESC 80A (X=580..645)
"""

from __future__ import annotations

import math
from typing import List, Tuple
import numpy as np

from aero_geom import (
    RG15_UPPER,
    RG15_LOWER,
    rg15_interp,
    rg15_profile_xy,
    rg15_spar_center_y,
    naca0009_yt,
    naca0009_profile_xy,
    naca0009_split_stabilizer_xy,
    _compute_pchip_slopes,
)

# ---------------------------------------------------------------------------
# 1. Rev 3 Fuselage Stations (L = 1100 mm, Continuous Smooth Teardrop Taper!)
# ---------------------------------------------------------------------------
FUSELAGE_STATIONS: List[Tuple[float, float]] = [
    # (X_mm, Diameter_mm)
    (0.0,    22.0),   # St.0: Bullet streamline nose tip
    (160.0, 118.0),   # St.1: Smooth ogive nose end / LiPo & start payload bay
    (350.0, 128.0),   # St.2: Max diameter (middle of 2x2 tight upright 250ml milk boxes!)
    (530.0, 118.0),   # St.3: Smooth continuous taper (aft of payload, mid-wing)
    (730.0,  90.0),   # St.4: Long gentle missile-like taper (NO sudden drop!)
    (950.0,  62.0),   # St.5: V-Tail Root LE (continuous smooth cone)
    (1100.0, 44.0),   # St.6: Sharp-tapered tail tip — EXACT mount for Pusher T-Motor AT3525 (OD 43 mm)!
]

FUSELAGE_SEGMENTS: List[Tuple[str, float, float]] = [
    ("Seg1_0_160",     0.0,   160.0),
    ("Seg2_160_350",   160.0, 350.0),
    ("Seg3_350_530",   350.0, 530.0),
    ("Seg4_530_730",   530.0, 730.0),
    ("Seg5_730_950",   730.0, 950.0),
    ("Seg6_950_1100",  950.0, 1100.0),
]

WALL_THICKNESS_MM = 12.0
CAVITY_X_START = 80.0
CAVITY_X_END = 660.0
INNER_TEMPLATE_STATIONS = [160.0, 350.0, 530.0]
CABLE_TUNNEL_DIAMETER = 12.0  # ESC -> Pusher AT3525 wire tunnel (X = 660..1100 mm)

# Flush curved top canopy/payload hatch (wide 82 mm opening so 2x2 milk boxes drop straight in from top!)
HATCH_X_START = 140.0
HATCH_X_END = 640.0
HATCH_WIDTH = 82.0
HATCH_CORNER_R = 22.0
HATCH_CLEARANCE = 0.8
HATCH_THICKNESS = 5.0

# Internal 3 mm plywood tray (clean single flat deck, zero upper-shelf obstruction!)
TRAY_Y_BOT = -30.0
TRAY_THICKNESS = 3.0
TRAY_Y_TOP = TRAY_Y_BOT + TRAY_THICKNESS  # -27.0 mm
TRAY_X_START = 98.0
TRAY_X_END = 656.0

# Payload: 4x Milk Box 250 ml (Official KRTI: 38 W x 54 H x 131 L mm, 2x2 TIGHT UPRIGHT!)
# Side-by-side touching with 1.0 mm center gap: Left box Z=[-38.5..-0.5], Right box Z=[+0.5..+38.5] (total W=77 mm, H=54 mm!)
# Front pair X=[212..343], Rear pair X=[345..476] (total length = 264 mm!)
MILK_L = 131.0
MILK_W = 38.0   # Upright orientation: 38 mm wide x 54 mm tall!
MILK_H = 54.0
MILK_POSITIONS: List[Tuple[float, float]] = [
    # (x_start_mm, z_center_mm)
    (212.0, -19.5),  # Front-Port
    (212.0, +19.5),  # Front-Starboard
    (345.0, -19.5),  # Rear-Port
    (345.0, +19.5),  # Rear-Starboard
]

# Rear Pusher Firewall (4 mm G10/Plywood at X = 1096..1100 mm, D = 44 mm) & T-Motor AT3525
REAR_FIREWALL_THICKNESS = 4.0
REAR_FIREWALL_DIAMETER = 44.0
MOTOR_OD = 43.0
TOW_HOOK_X = 450.0   # 20 mm ahead of CG
CG_X = 470.0         # Balanced CG (~28.6% MAC)

# ---------------------------------------------------------------------------
# 2. Main Wing Parameters (Low-Wing RG-15, Span 1400 mm)
# ---------------------------------------------------------------------------
WING_SPAN = 1400.0
WING_SEMI_SPAN = 700.0
WING_ROOT_CHORD = 210.0
WING_TIP_CHORD = 130.0
WING_ROOT_LE_X = 410.0
WING_ROOT_TE_X = 620.0
WING_SPAR_X = 473.0  # Exact straight 30% chord line (410 + 0.30*210)
WING_TIP_LE_X = WING_SPAR_X - 0.30 * WING_TIP_CHORD  # 434.0 mm
WING_TIP_TE_X = WING_SPAR_X + 0.70 * WING_TIP_CHORD  # 564.0 mm
WING_DIHEDRAL_DEG = 2.5
WING_INCIDENCE_DEG = 0.5
WING_ROOT_Y_CHORD30 = -53.5  # Belly flush (~-59.3 vs R=-60.8), +10.6 mm clear below tray Y=-30!
WING_SPAR_OD = 10.0
WING_SPAR_ID = 8.0
WING_SPAR_HALF_SPAN = 600.0

# ---------------------------------------------------------------------------
# 3. V-Tail Parameters (NACA 0009, 40 deg dihedral / 100 deg V, 250 mm true span)
# ---------------------------------------------------------------------------
VTAIL_ROOT_CHORD = 150.0
VTAIL_TIP_CHORD = 95.0
VTAIL_ROOT_LE_X = 950.0
VTAIL_ROOT_TE_X = 1100.0
VTAIL_TRUE_SPAN = 250.0
VTAIL_DIHEDRAL_DEG = 40.0
VTAIL_INCLUDED_ANGLE_DEG = 100.0
VTAIL_INCIDENCE_DEG = 0.0
VTAIL_HINGE_FRAC = 0.70
VTAIL_HINGE_X = VTAIL_ROOT_LE_X + VTAIL_HINGE_FRAC * VTAIL_ROOT_CHORD  # 1055.0 mm
VTAIL_TIP_LE_X = VTAIL_HINGE_X - VTAIL_HINGE_FRAC * VTAIL_TIP_CHORD    # 988.5 mm
VTAIL_TIP_TE_X = VTAIL_HINGE_X + (1.0 - VTAIL_HINGE_FRAC) * VTAIL_TIP_CHORD  # 1083.5 mm
VTAIL_SPAR_FRAC = 0.30
VTAIL_ROOT_SPAR_X = VTAIL_ROOT_LE_X + VTAIL_SPAR_FRAC * VTAIL_ROOT_CHORD  # 995.0 mm
VTAIL_TIP_SPAR_X = VTAIL_TIP_LE_X + VTAIL_SPAR_FRAC * VTAIL_TIP_CHORD     # 1017.0 mm
VTAIL_SPAR_OD = 5.0
VTAIL_SPAR_ID = 3.0
VTAIL_SPAR_LENGTH = 232.0
VTAIL_ROOT_Y = 0.0


# ---------------------------------------------------------------------------
# Monotone PCHIP Fuselage OML Radius
# ---------------------------------------------------------------------------
_ST_X = np.array([s[0] for s in FUSELAGE_STATIONS], dtype=float)
_ST_R = np.array([s[1] / 2.0 for s in FUSELAGE_STATIONS], dtype=float)
_ST_D = _compute_pchip_slopes(_ST_X, _ST_R)


def fuselage_radius(x: float) -> float:
    x = float(np.clip(x, _ST_X[0], _ST_X[-1]))
    idx = int(np.searchsorted(_ST_X, x, side="right")) - 1
    idx = max(0, min(idx, len(_ST_X) - 2))
    h = _ST_X[idx + 1] - _ST_X[idx]
    t = (x - _ST_X[idx]) / h
    t2 = t * t
    t3 = t2 * t
    return float(
        (2.0 * t3 - 3.0 * t2 + 1.0) * _ST_R[idx]
        + (t3 - 2.0 * t2 + t) * h * _ST_D[idx]
        + (-2.0 * t3 + 3.0 * t2) * _ST_R[idx + 1]
        + (t3 - t2) * h * _ST_D[idx + 1]
    )


def fuselage_inner_radius(x: float) -> float:
    return fuselage_radius(x) - WALL_THICKNESS_MM


def tray_half_width(x: float, y_level: float = TRAY_Y_BOT, margin_mm: float = 1.2) -> float:
    r_in = fuselage_inner_radius(x)
    y_abs = abs(y_level)
    if r_in <= y_abs + margin_mm:
        return 0.0
    return math.sqrt(r_in * r_in - y_abs * y_abs) - margin_mm


def wing_section_params(z_abs: float) -> dict:
    frac = float(np.clip(z_abs / WING_SEMI_SPAN, 0.0, 1.0))
    chord = WING_ROOT_CHORD + frac * (WING_TIP_CHORD - WING_ROOT_CHORD)
    y_30 = WING_ROOT_Y_CHORD30 + z_abs * math.tan(math.radians(WING_DIHEDRAL_DEG))
    y_spar, thick_30 = rg15_spar_center_y(chord, y_30, WING_INCIDENCE_DEG)
    return {
        "z": z_abs,
        "chord": chord,
        "le_x": WING_SPAR_X - 0.30 * chord,
        "te_x": WING_SPAR_X + 0.70 * chord,
        "x_30": WING_SPAR_X,
        "y_30": y_30,
        "y_spar": y_spar,
        "thick_30": thick_30,
    }


if __name__ == "__main__":
    print("=== REV 3 (PALKONJET CONTINUOUS TAPER + 2x2 UPRIGHT MILK) AUDIT ===")
    for x, d in FUSELAGE_STATIONS:
        r = fuselage_radius(x)
        print(f"  X={x:6.1f} mm | D_out={2*r:6.2f} | D_in={2*(r-12):6.2f}")
    # Check clearances
    print("\n--- Clearances ---")
    for x in [102, 160, 208]:
        ri = fuselage_inner_radius(x)
        print(f"  LiPo (X=102..208, 44x30 @ Y=-26.8..+3.2) @ X={x}: R_in={ri:.2f} vs 34.67 -> {ri-34.67:+.2f} mm")
    for x in [212, 343, 350, 476]:
        ri = fuselage_inner_radius(x)
        print(f"  2x2 Milk (X=212..476, 77Wx54H @ Y=-26.8..+27.2) @ X={x}: R_in={ri:.2f} vs 47.14 -> {ri-47.14:+.2f} mm")
    for x in [486, 571]:
        ri = fuselage_inner_radius(x)
        print(f"  Pixhawk (X=486..571, 44x12 @ Y=-26.8..-14.8) @ X={x}: R_in={ri:.2f} vs 34.67 -> {ri-34.67:+.2f} mm")
    for x in [580, 645]:
        ri = fuselage_inner_radius(x)
        print(f"  ESC (X=580..645, 32x15 @ Y=-26.8..-11.8) @ X={x}: R_in={ri:.2f} vs 31.21 -> {ri-31.21:+.2f} mm")
    pts = rg15_profile_xy(WING_ROOT_CHORD, WING_SPAR_X, WING_ROOT_Y_CHORD30, WING_INCIDENCE_DEG)
    print(f"  Wing root Y=[{min(p[1] for p in pts):.2f}, {max(p[1] for p in pts):.2f}] vs Belly@473={-fuselage_radius(473):.2f}, TrayBot={TRAY_Y_BOT}")
    print(f"  Gap Wing Top -> Tray Bot = {TRAY_Y_BOT - max(p[1] for p in pts):.2f} mm")
    print(f"  Tray half-width @ X=100: {tray_half_width(100):.1f} | @ X=212: {tray_half_width(212):.1f} | @ X=350: {tray_half_width(350):.1f} | @ X=476: {tray_half_width(476):.1f} | @ X=645: {tray_half_width(645):.1f} mm")
    # CG check
    items = [
        ("LiPo 6S (480g)", 480, 155.0),
        ("4x Milk 2x2 (1080g)", 1080, 344.0),
        ("Pixhawk (60g)", 60, 528.5),
        ("ESC (80g)", 80, 612.5),
        ("AT3525+Prop (290g)", 290, 1135.0),
        ("V-Tail (140g)", 140, 1025.0),
        ("Wing (360g)", 360, 494.0),
        ("Fuselage (380g)", 380, 470.0),
    ]
    xcg = sum(m * x for _, m, x in items) / sum(m for _, m, _ in items)
    print(f"  Target CG = {CG_X:.1f} mm | Calc CG = {xcg:.1f} mm (err = {xcg - CG_X:+.1f} mm)")
