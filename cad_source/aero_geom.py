"""Shared parametric geometry and airfoil math for KRTI Racing Plane (Low-Wing V-Tail).

Coordinate system (matches SolidWorks default planes):
  X = longitudinal axis (mm): 0 at nose/firewall, +1050 at tail tip
  Y = vertical axis (mm): +Y up, -Y down
  Z = lateral/spanwise axis (mm): +Z starboard (right), -Z port (left)

Planes in SolidWorks:
  Front Plane = XY plane (Z = 0, longitudinal plane of symmetry)
  Top Plane   = XZ plane (Y = 0, horizontal plane)
  Right Plane = YZ plane (X = 0, nose / firewall station)
"""

from __future__ import annotations

import math
from typing import List, Tuple

import numpy as np

# ---------------------------------------------------------------------------
# 1. Fuselage Stations (Axisymmetric Circular OML)
# ---------------------------------------------------------------------------
FUSELAGE_STATIONS: List[Tuple[float, float]] = [
    # (X_mm, Diameter_mm)
    (0.0, 40.0),      # Firewall / Spinner
    (150.0, 96.0),    # Akhir Nose (ogive halus)
    (300.0, 100.0),   # Root LE Sayap (diameter maksimal)
    (510.0, 96.0),    # Root TE Sayap
    (700.0, 46.0),    # Akhir Taper (transisi halus)
    (900.0, 36.0),    # Root LE V-Tail
    (1050.0, 28.0),   # Ujung Ekor
]

FUSELAGE_SEGMENTS: List[Tuple[str, float, float]] = [
    ("Seg1_0_150", 0.0, 150.0),
    ("Seg2_150_300", 150.0, 300.0),
    ("Seg3_300_510", 300.0, 510.0),
    ("Seg4_510_700", 510.0, 700.0),
    ("Seg5_700_900", 700.0, 900.0),
    ("Seg6_900_1050", 900.0, 1050.0),
]

WALL_THICKNESS_MM = 12.0
CAVITY_X_START = 60.0
CAVITY_X_END = 500.0
INNER_TEMPLATE_STATIONS = [150.0, 300.0, 510.0]

# Canopy / Hatch opening (top +Y)
HATCH_X_START = 115.0
HATCH_X_END = 455.0
HATCH_WIDTH = 62.0
HATCH_CORNER_R = 20.0
HATCH_CLEARANCE = 0.8
HATCH_THICKNESS = 5.0

# Internal 3 mm plywood tray
TRAY_Y_BOT = -22.0
TRAY_THICKNESS = 3.0
TRAY_Y_TOP = TRAY_Y_BOT + TRAY_THICKNESS  # -19.0 mm
TRAY_X_START = 75.0
TRAY_X_END = 490.0

# Hardpoints & CG
FIREWALL_THICKNESS = 3.0
FIREWALL_DIAMETER = 40.0
TOW_HOOK_X = 340.0
CG_X = 360.0

# ---------------------------------------------------------------------------
# 2. Main Wing Parameters (Low-Wing, RG-15)
# ---------------------------------------------------------------------------
WING_SPAN = 1400.0
WING_SEMI_SPAN = WING_SPAN / 2.0  # 700.0 mm
WING_ROOT_CHORD = 210.0
WING_TIP_CHORD = 130.0
WING_ROOT_LE_X = 300.0
WING_ROOT_TE_X = 510.0
WING_SPAR_X = 363.0  # Exact straight 30% chord line
WING_TIP_LE_X = WING_SPAR_X - 0.30 * WING_TIP_CHORD  # 324.0 mm
WING_TIP_TE_X = WING_SPAR_X + 0.70 * WING_TIP_CHORD  # 454.0 mm
WING_DIHEDRAL_DEG = 2.5
WING_INCIDENCE_DEG = 0.5
WING_ROOT_Y_CHORD30 = -43.5  # Lower belly flush at Y ~ -49.3 mm
WING_SPAR_OD = 10.0
WING_SPAR_ID = 8.0
WING_SPAR_HALF_SPAN = 600.0  # Leaves 100 mm solid foam at each wingtip

# ---------------------------------------------------------------------------
# 3. V-Tail Parameters (NACA 0009, Ruddervator)
# ---------------------------------------------------------------------------
VTAIL_ROOT_CHORD = 150.0
VTAIL_TIP_CHORD = 95.0
VTAIL_ROOT_LE_X = 900.0
VTAIL_ROOT_TE_X = 1050.0
VTAIL_TRUE_SPAN = 250.0
VTAIL_DIHEDRAL_DEG = 40.0       # From horizontal; included V-angle = 100 deg
VTAIL_INCLUDED_ANGLE_DEG = 100.0
VTAIL_INCIDENCE_DEG = 0.0
VTAIL_HINGE_FRAC = 0.70         # 30% chord ruddervator measured from TE
VTAIL_HINGE_X = VTAIL_ROOT_LE_X + VTAIL_HINGE_FRAC * VTAIL_ROOT_CHORD  # 1005.0 mm
VTAIL_TIP_LE_X = VTAIL_HINGE_X - VTAIL_HINGE_FRAC * VTAIL_TIP_CHORD    # 938.5 mm
VTAIL_TIP_TE_X = VTAIL_HINGE_X + (1.0 - VTAIL_HINGE_FRAC) * VTAIL_TIP_CHORD  # 1033.5 mm
VTAIL_SPAR_FRAC = 0.30
VTAIL_ROOT_SPAR_X = VTAIL_ROOT_LE_X + VTAIL_SPAR_FRAC * VTAIL_ROOT_CHORD  # 945.0 mm
VTAIL_TIP_SPAR_X = VTAIL_TIP_LE_X + VTAIL_SPAR_FRAC * VTAIL_TIP_CHORD     # 967.0 mm
VTAIL_SPAR_OD = 5.0
VTAIL_SPAR_ID = 3.0
VTAIL_SPAR_LENGTH = 232.0
VTAIL_ROOT_Y = 0.0  # Centered on circular tail axis (Y=0, Z=0) for 100% axisymmetric fin root fit


# ---------------------------------------------------------------------------
# Monotone Cubic Hermite (Fritsch-Carlson PCHIP) Fuselage OML Radius
# ---------------------------------------------------------------------------
def _compute_pchip_slopes(xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """Compute monotone PCHIP tangent slopes at knot points (zero overshoot)."""
    n = len(xs)
    h = np.diff(xs)
    delta = np.diff(ys) / h
    d = np.zeros(n, dtype=float)
    for k in range(1, n - 1):
        if delta[k - 1] * delta[k] > 0.0:
            w1 = 2.0 * h[k] + h[k - 1]
            w2 = h[k] + 2.0 * h[k - 1]
            d[k] = (w1 + w2) / (w1 / delta[k - 1] + w2 / delta[k])
        else:
            d[k] = 0.0
    # Endpoint slopes (shape-preserving one-sided 3-point formula)
    d0 = ((2.0 * h[0] + h[1]) * delta[0] - h[0] * delta[1]) / (h[0] + h[1])
    if np.sign(d0) != np.sign(delta[0]):
        d0 = 0.0
    elif np.sign(delta[0]) != np.sign(delta[1]) and abs(d0) > abs(3.0 * delta[0]):
        d0 = 3.0 * delta[0]
    d[0] = d0

    dn = ((2.0 * h[-1] + h[-2]) * delta[-1] - h[-1] * delta[-2]) / (h[-1] + h[-2])
    if np.sign(dn) != np.sign(delta[-1]):
        dn = 0.0
    elif np.sign(delta[-1]) != np.sign(delta[-2]) and abs(dn) > abs(3.0 * delta[-1]):
        dn = 3.0 * delta[-1]
    d[-1] = dn
    return d


_ST_X = np.array([s[0] for s in FUSELAGE_STATIONS], dtype=float)
_ST_R = np.array([s[1] / 2.0 for s in FUSELAGE_STATIONS], dtype=float)
_ST_D = _compute_pchip_slopes(_ST_X, _ST_R)


def fuselage_radius(x: float) -> float:
    """Evaluate smooth C1 monotone fuselage outer radius (mm) at station x (0..1050 mm)."""
    x = float(np.clip(x, _ST_X[0], _ST_X[-1]))
    idx = int(np.searchsorted(_ST_X, x, side="right")) - 1
    idx = max(0, min(idx, len(_ST_X) - 2))
    h = _ST_X[idx + 1] - _ST_X[idx]
    t = (x - _ST_X[idx]) / h
    t2 = t * t
    t3 = t2 * t
    h00 = 2.0 * t3 - 3.0 * t2 + 1.0
    h10 = t3 - 2.0 * t2 + t
    h01 = -2.0 * t3 + 3.0 * t2
    h11 = t3 - t2
    return float(
        h00 * _ST_R[idx]
        + h10 * h * _ST_D[idx]
        + h01 * _ST_R[idx + 1]
        + h11 * h * _ST_D[idx + 1]
    )


def fuselage_inner_radius(x: float) -> float:
    """Inner cavity radius (mm) = R_out(x) - 12.0 mm."""
    return fuselage_radius(x) - WALL_THICKNESS_MM


def tray_half_width(x: float, margin_mm: float = 0.8) -> float:
    """Half-width of flat internal plywood tray at Y = TRAY_Y_BOT inside circular cavity."""
    r_in = fuselage_inner_radius(x)
    y_abs = abs(TRAY_Y_BOT)
    if r_in <= y_abs + margin_mm:
        return 0.0
    return math.sqrt(r_in * r_in - y_abs * y_abs) - margin_mm


# ---------------------------------------------------------------------------
# Authentic UIUC / Selig RG-15 Airfoil Coordinates (8.92% thickness, 1.77% camber)
# ---------------------------------------------------------------------------
RG15_UPPER: List[Tuple[float, float]] = [
    (1.00000, 0.00000),
    (0.99671, 0.00054),
    (0.98726, 0.00229),
    (0.97237, 0.00514),
    (0.95248, 0.00865),
    (0.92764, 0.01254),
    (0.89810, 0.01685),
    (0.86427, 0.02152),
    (0.82660, 0.02644),
    (0.78557, 0.03149),
    (0.74165, 0.03654),
    (0.69537, 0.04146),
    (0.64723, 0.04612),
    (0.59778, 0.05039),
    (0.54753, 0.05414),
    (0.49702, 0.05727),
    (0.44676, 0.05966),
    (0.39727, 0.06123),
    (0.34902, 0.06190),
    (0.30248, 0.06162),
    (0.25809, 0.06036),
    (0.21624, 0.05810),
    (0.17730, 0.05486),
    (0.14161, 0.05068),
    (0.10945, 0.04564),
    (0.08108, 0.03985),
    (0.05673, 0.03343),
    (0.03658, 0.02654),
    (0.02076, 0.01935),
    (0.00932, 0.01214),
    (0.00235, 0.00526),
    (0.00000, 0.00000),
]

RG15_LOWER: List[Tuple[float, float]] = [
    (0.00000, 0.00000),
    (0.00336, -0.00534),
    (0.01247, -0.01006),
    (0.02670, -0.01436),
    (0.04596, -0.01811),
    (0.07010, -0.02123),
    (0.09896, -0.02372),
    (0.13224, -0.02559),
    (0.16963, -0.02688),
    (0.21073, -0.02762),
    (0.25509, -0.02785),
    (0.30221, -0.02762),
    (0.35156, -0.02696),
    (0.40257, -0.02590),
    (0.45463, -0.02446),
    (0.50713, -0.02262),
    (0.55944, -0.02025),
    (0.61128, -0.01717),
    (0.66244, -0.01366),
    (0.71237, -0.01015),
    (0.76037, -0.00691),
    (0.80575, -0.00413),
    (0.84779, -0.00192),
    (0.88583, -0.00034),
    (0.91925, 0.00062),
    (0.94748, 0.00101),
    (0.97003, 0.00097),
    (0.98652, 0.00064),
    (0.99660, 0.00021),
    (1.00000, 0.00000),
]


def rg15_interp(u: float) -> Tuple[float, float]:
    """Return (y_upper_norm, y_lower_norm) of RG-15 at normalized chord u in [0, 1]."""
    up_x = [p[0] for p in reversed(RG15_UPPER)]
    up_y = [p[1] for p in reversed(RG15_UPPER)]
    lo_x = [p[0] for p in RG15_LOWER]
    lo_y = [p[1] for p in RG15_LOWER]
    return float(np.interp(u, up_x, up_y)), float(np.interp(u, lo_x, lo_y))


def rg15_profile_xy(
    chord: float,
    x_30: float = 0.0,
    y_30: float = 0.0,
    incidence_deg: float = 0.0,
    step: int = 1,
    te_thick_mm: float = 0.0,
) -> List[Tuple[float, float]]:
    """Return closed RG-15 loop [(x, y), ...] from TE -> upper -> LE -> lower -> TE.

    Positive incidence_deg lifts LE (+Y) and drops TE (-Y), pivoting around (x_30, y_30).
    """
    up = RG15_UPPER[::step]
    if up[-1] != (0.0, 0.0):
        up.append((0.0, 0.0))
    lo = RG15_LOWER[1::step]
    if lo[-1] != (1.0, 0.0):
        lo.append((1.0, 0.0))

    # Optional tiny finite TE thickness for clean lofting / CNC
    raw_up = [(u * chord, y * chord + 0.5 * te_thick_mm * u) for u, y in up]
    raw_lo = [(u * chord, y * chord - 0.5 * te_thick_mm * u) for u, y in lo]

    pts_local = raw_up + raw_lo
    rad = math.radians(-incidence_deg)  # -angle rotates LE (-dx) upward (+dy)
    ca, sa = math.cos(rad), math.sin(rad)
    pivot_x = 0.30 * chord
    out: List[Tuple[float, float]] = []
    for px, py in pts_local:
        dx = px - pivot_x
        rx = dx * ca - py * sa + x_30
        ry = dx * sa + py * ca + y_30
        out.append((rx, ry))
    return out


def rg15_spar_center_y(chord: float, y_30: float, incidence_deg: float = 0.0) -> Tuple[float, float]:
    """Return (y_spar_center, thickness_at_30pct) for RG-15 at 30% chord."""
    yu, yl = rg15_interp(0.30)
    y_mid_norm = 0.5 * (yu + yl)
    thick = (yu - yl) * chord
    # Pivot is at (0.30*c, 0), so pure y_mid rotates slightly in X by -y_mid*sin(-inc) ~ 0.03 mm
    rad = math.radians(-incidence_deg)
    y_center = y_30 + y_mid_norm * chord * math.cos(rad)
    return y_center, thick


def wing_section_params(z_abs: float) -> dict:
    """Compute exact wing section parameters at spanwise station |Z| in [0, 700] mm."""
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


# ---------------------------------------------------------------------------
# NACA 0009 Symmetric Airfoil (Closed Trailing Edge)
# ---------------------------------------------------------------------------
def naca0009_yt(u: float) -> float:
    """Half-thickness of NACA 0009 at normalized chord u in [0, 1] (closed TE)."""
    u = float(np.clip(u, 0.0, 1.0))
    return 5.0 * 0.09 * (
        0.2969 * math.sqrt(u)
        - 0.1260 * u
        - 0.3516 * u * u
        + 0.2843 * u ** 3
        - 0.1036 * u ** 4
    )


def naca0009_profile_xy(
    chord: float,
    le_x: float = 0.0,
    y_center: float = 0.0,
    n_half: int = 24,
    te_thick_mm: float = 0.0,
) -> List[Tuple[float, float]]:
    """Return closed NACA 0009 loop TE -> upper -> LE -> lower -> TE."""
    angles = np.linspace(0.0, math.pi, n_half + 1)
    us = 0.5 * (1.0 + np.cos(angles))  # 1.0 down to 0.0
    up = [(le_x + u * chord, y_center + (naca0009_yt(u) * chord + 0.5 * te_thick_mm * u)) for u in us]
    lo = [
        (le_x + u * chord, y_center - (naca0009_yt(u) * chord + 0.5 * te_thick_mm * u))
        for u in reversed(us[:-1])
    ]
    return up + lo


def naca0009_split_stabilizer_xy(
    chord: float,
    le_x: float = 0.0,
    hinge_frac: float = VTAIL_HINGE_FRAC,
    gap_mm: float = 0.6,
    n_half: int = 20,
) -> Tuple[List[Tuple[float, float]], List[Tuple[float, float]]]:
    """Return (stabilizer_loop, ruddervator_loop) split cleanly at hinge_frac with bevel clearance.

    Stabilizer: u in [0, hinge_frac], closed at rear vertical face X_hinge - gap/2.
    Ruddervator: u in [hinge_frac, 1], V-beveled nose at X_hinge + gap/2 clearing +/-25 deg.
    """
    x_hinge = le_x + hinge_frac * chord
    x_stab_back = x_hinge - 0.5 * gap_mm
    u_stab_end = (x_stab_back - le_x) / chord

    # Stabilizer: rear-top -> upper -> LE -> lower -> rear-bot -> rear-top
    angles = np.linspace(0.0, math.pi, n_half + 1)
    us = u_stab_end * 0.5 * (1.0 + np.cos(angles))  # u_stab_end down to 0
    stab_up = [(le_x + u * chord, naca0009_yt(u) * chord) for u in us]
    stab_lo = [(le_x + u * chord, -naca0009_yt(u) * chord) for u in reversed(us[:-1])]
    stab = stab_up + stab_lo + [stab_up[0]]

    # Ruddervator: bevel tip at (x_hinge + 0.25*gap, 0) with 35 deg bevel to upper/lower skins
    yt_h = naca0009_yt(hinge_frac) * chord
    bevel_dx = yt_h * math.tan(math.radians(30.0))  # allows >28 deg deflection each way!
    x_rud_nose = x_hinge + 0.3 * gap_mm
    x_rud_shoulder = x_rud_nose + bevel_dx
    u_shoulder = min(0.95, (x_rud_shoulder - le_x) / chord)

    us_r = np.linspace(u_shoulder, 1.0, 10)
    rud_up = [(le_x + u * chord, naca0009_yt(u) * chord) for u in us_r]
    rud_lo = [(le_x + u * chord, -naca0009_yt(u) * chord) for u in reversed(us_r[:-1])]
    rud = [(x_rud_nose, 0.0)] + rud_up + rud_lo + [(x_rud_nose, 0.0)]
    return stab, rud
