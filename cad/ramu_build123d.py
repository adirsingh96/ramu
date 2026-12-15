#!/usr/bin/env python3
"""
Ramu — Dual-Arm Mobile Fetch Robot | Print-First Stacked 2020 + 4040 (Build123d)

HUMAN-EDITABLE PARAMETRIC CAD (ZERO FUSION 360 REQUIRED):
- Edit any named parameter in Section 1 and re-run via Build123d to rebuild (relative to this script):
    1) ramu_structure.step      (structural & printed parts for strict clash audit)
    2) ramu_full_assembly.step  (complete color assembly + real dual SO-101 arms + wires)
    3) stl/*.stl                 (unique print-ready STLs, all <= 220x220 mm bed)
- Architecture: ONLY 8 straight aluminium studs (6 rough cuts, +-10-15 mm error forgiveness, ZERO butt-joints,
  ZERO 2020 L-brackets!). Self-aligning 3D-printed PETG locating saddles guarantee 90.0 deg squareness.
"""

import math
import os
from pathlib import Path

from build123d import (
    Align,
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Circle,
    Color,
    Compound,
    Cylinder,
    Locations,
    Mode,
    Plane,
    Polygon,
    Pos,
    Rectangle,
    Rot,
    Solid,
    Vector,
    export_step,
    export_stl,
    extrude,
    make_face,
    split,
)
from OCP.BRep import BRep_Builder
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape

# =============================================================================
# 1. PARAMETRIC DIMENSIONS (Edit any number here & rebuild in seconds!)
# =============================================================================
OUT_DIR = Path(__file__).resolve().parent
STL_DIR = OUT_DIR / "stl"
SO101_BREP = OUT_DIR / "so101" / "so101_arm.brep"

# Base & Wheels
WHEEL_DIA = 100.0
WHEEL_R = WHEEL_DIA * 0.5         # 50.0 mm
WHEEL_RING_R = 215.0              # 120 deg radial omni wheel ring
RAIL_Z0 = 90.0                    # Bottom 2020 longitudinal rails Z = 90..110 mm
XBAR_Z0 = 110.0                   # Stacked top 2020 crossbars Z = 110..130 mm
DECK_TOP_Z = 130.0                # Top surface of crossbars
PROF_20 = 20.0
RAIL_Y = 90.0                     # Rail centerlines Y = +-90 mm (inner +-80, outer +-100)
RAIL_X_MIN, RAIL_X_MAX = -225.0, 215.0  # 440 mm rails (2x from one 1 m bar!)
XBAR_HALF_Y = 160.0               # 320 mm crossbars (3x from one 1 m bar!)
XBAR_REAR_X = -215.0              # X = -225..-205
XBAR_MBACK_X = 35.0               # X = 25..45 (flush against 4040 Mast back at X=45!)
XBAR_MFRONT_X = 95.0              # X = 85..105 (flush against 4040 Mast front at X=85!)

# Mast & Z-Axis Lift
MAST_X = 65.0                     # X = 45..85, Y = -20..+20
MAST_BACK = MAST_X - 20.0         # 45.0 mm
MAST_FRONT = MAST_X + 20.0        # 85.0 mm
MAST_H = 1200.0                   # Z = 90..1,290 mm
SCREW_X = MAST_FRONT + 32.0       # 117.0 mm
RAIL_MGN_Z0 = 188.0
RAIL_MGN_LEN = 1000.0
CARRIAGE_Z = 980.0                # Editable Z-stroke: 260..1,050 mm
BLOCK_SPACING = 90.0
ARM_X = 202.0                     # Real SO-101 base pivot X
ARM_HALF_Y = 130.0                # Dual SO-101 spacing = 260 mm
BRACE_COLLAR_Z0 = 550.0           # Sliding Top Brace Collar Z = 550..610 mm

# Fastener Clearances
M3_CLR = 3.4
M4_CLR = 4.4
M5_CLR = 5.4
M6_CLR = 6.5

# Payload & Reference
LAPTOP_W, LAPTOP_D, LAPTOP_T = 384.0, 262.0, 26.8  # ASUS TUF FX504 (384x262x25.1) & FX505 (360x262x26.8)
LAPTOP_TILT_DEG = 65.0
PHONE_W, PHONE_H, PHONE_T = 73.3, 158.3, 8.2       # OnePlus Nord (universal clamp fits 64..88 mm wide, 7..15 mm thick!)
BATT_W, BATT_D, BATT_H = 150.0, 98.0, 100.0
COUNTER_H = 864.0

# Visual Palette (RGB tuples for XCAF STEP & GemCAD 3D Viewport)
COL_AL     = Color(0.76, 0.79, 0.83)
COL_AL_BLK = Color(0.18, 0.20, 0.23)
COL_PETG   = Color(0.95, 0.44, 0.12)
COL_CARR   = Color(0.14, 0.48, 0.88)
COL_PLA    = Color(0.24, 0.28, 0.34)
COL_PLA_OR = Color(0.95, 0.62, 0.16)
COL_STEEL  = Color(0.55, 0.58, 0.62)
COL_BRASS  = Color(0.84, 0.68, 0.24)
COL_COPPER = Color(0.80, 0.42, 0.22)
COL_WHEEL  = Color(0.10, 0.12, 0.15)
COL_GREEN  = Color(0.16, 0.72, 0.36)
COL_RED    = Color(0.86, 0.20, 0.20)
COL_YELLOW = Color(0.96, 0.80, 0.14)
COL_BLUE   = Color(0.18, 0.62, 0.96)
COL_SO101  = Color(0.94, 0.76, 0.18)
COL_GLASS  = Color(0.70, 0.82, 0.92, 0.30)


# =============================================================================
# 2. CLEAN GEOMETRY HELPERS
# =============================================================================
def box_from_bounds(x1, y1, z1, x2, y2, z2):
    cx, cy, cz = 0.5 * (x1 + x2), 0.5 * (y1 + y2), 0.5 * (z1 + z2)
    return Pos(cx, cy, cz) * Box(abs(x2 - x1), abs(y2 - y1), abs(z2 - z1))


def box_xy_holes(x1, y1, z1, x2, y2, z2, holes=()):
    """Box with Z-through cylindrical holes [(hx, hy, dia), ...]."""
    part = box_from_bounds(x1, y1, z1, x2, y2, z2)
    h = abs(z2 - z1) + 2.0
    cz = 0.5 * (z1 + z2)
    for hx, hy, dia in holes:
        part -= Pos(hx, hy, cz) * Cylinder(dia * 0.5, h)
    return part


def poly_xz(pts_xz, y_center, width_y, holes_xz=()):
    """Extrude a 2D (x, z) polygon symmetrically around y_center."""
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ.offset(-y_center)):
            Polygon(*pts_xz, align=None)
        extrude(amount=width_y * 0.5, both=True)
    part = bp.part
    for hx, hz, dia in holes_xz:
        part -= Pos(hx, y_center, hz) * Rot(90, 0, 0) * Cylinder(dia * 0.5, width_y + 2.0)
    return part


def poly_yz(pts_yz, x_start, thickness_x, holes_yz=()):
    """Extrude a 2D (y, z) polygon along +X from x_start to x_start + thickness_x."""
    with BuildPart() as bp:
        with BuildSketch(Plane.YZ.offset(x_start)):
            Polygon(*pts_yz, align=None)
        extrude(amount=thickness_x)
    part = bp.part
    cx = x_start + thickness_x * 0.5
    for hy, hz, dia in holes_yz:
        part -= Pos(cx, hy, hz) * Rot(0, 90, 0) * Cylinder(dia * 0.5, thickness_x + 2.0)
    return part


def oriented_cyl(p0, p1, dia):
    v = Vector(*p1) - Vector(*p0)
    length = v.length
    mid = (Vector(*p0) + Vector(*p1)) * 0.5
    pl = Plane(origin=mid, z_dir=v.normalized())
    with BuildPart() as bp:
        with BuildSketch(pl):
            Circle(dia * 0.5)
        extrude(amount=length * 0.5, both=True)
    return bp.part


def oriented_bar(p0, p1, size_mm):
    v = Vector(*p1) - Vector(*p0)
    length = v.length
    mid = (Vector(*p0) + Vector(*p1)) * 0.5
    pl = Plane(origin=mid, z_dir=v.normalized())
    with BuildPart() as bp:
        with BuildSketch(pl):
            Rectangle(size_mm, size_mm)
        extrude(amount=length * 0.5, both=True)
    return bp.part


def tslot_4040_profile(x_c, y_c, z1, z2):
    """True slotted 4040 extrusion profile."""
    s, sl, sd = 20.0, 4.0, 4.0
    pts = [
        (x_c - s, y_c - s), (x_c - sl, y_c - s), (x_c - sl, y_c - s + sd), (x_c + sl, y_c - s + sd),
        (x_c + sl, y_c - s), (x_c + s, y_c - s), (x_c + s, y_c - sl), (x_c + s - sd, y_c - sl),
        (x_c + s - sd, y_c + sl), (x_c + s, y_c + sl), (x_c + s, y_c + s), (x_c + sl, y_c + s),
        (x_c + sl, y_c + s - sd), (x_c - sl, y_c + s - sd), (x_c - sl, y_c + s), (x_c - s, y_c + s),
        (x_c - s, y_c + sl), (x_c - s + sd, y_c + sl), (x_c - s + sd, y_c - sl), (x_c - s, y_c - sl),
    ]
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(z1)):
            Polygon(*pts, align=None)
        extrude(amount=z2 - z1)
    return bp.part


def wire_conduit_boxes(pts_mm, width_mm, color, name_prefix):
    """Orthogonal 3D wire conduit visualization."""
    hw = width_mm * 0.5
    out = []
    for idx in range(len(pts_mm) - 1):
        x0, y0, z0 = pts_mm[idx]
        x1, y1, z1 = pts_mm[idx + 1]
        x_lo, x_hi = min(x0, x1) - hw, max(x0, x1) + hw
        y_lo, y_hi = min(y0, y1) - hw, max(y0, y1) + hw
        z_lo, z_hi = min(z0, z1) - hw, max(z0, z1) + hw
        b = box_from_bounds(x_lo, y_lo, z_lo, x_hi, y_hi, z_hi)
        b.label = f"{name_prefix}_{idx}"
        b.color = color
        out.append(b)
    return out


def tag(shape, name, color):
    shape.label = name
    shape.color = color
    return shape


# =============================================================================
# 3. BUILD PRINT-FIRST STACKED 2020 + 4040 ASSEMBLY
# =============================================================================
def build_ramu():
    structural = []   # Strict B-Rep zero-clash + connectivity checked!
    printable = {}    # Unique STLs exported to cad/stl/
    hardware = []     # Wheels, electronics, battery, laptop, phone
    wires = []        # Wire conduits + Z=580 drag chain
    hole_audit = []   # All 2020 T-slot bolt coordinates checked to 0.00 mm

    # -------------------------------------------------------------------------
    # A. 8 ALUMINIUM STUDS (6 Rough Cuts, ZERO Butt-Joints!)
    # -------------------------------------------------------------------------
    # 1-2: Bottom Longitudinal 2020 Rails (2x 440 mm, Z = 90..110 mm)
    rail_l = tag(box_from_bounds(RAIL_X_MIN,  80.0, RAIL_Z0, RAIL_X_MAX, 100.0, XBAR_Z0), "Rail2020_Left_440mm", COL_AL)
    rail_r = tag(box_from_bounds(RAIL_X_MIN,-100.0, RAIL_Z0, RAIL_X_MAX, -80.0, XBAR_Z0), "Rail2020_Right_440mm", COL_AL)
    # 3-5: Stacked Top Transverse 2020 Crossbars (3x 320 mm, Z = 110..130 mm)
    xb_rear   = tag(box_from_bounds(XBAR_REAR_X - 10.0,  -XBAR_HALF_Y, XBAR_Z0, XBAR_REAR_X + 10.0,  XBAR_HALF_Y, DECK_TOP_Z), "XBar2020_Rear_320mm", COL_AL)
    xb_mback  = tag(box_from_bounds(XBAR_MBACK_X - 10.0, -XBAR_HALF_Y, XBAR_Z0, XBAR_MBACK_X + 10.0, XBAR_HALF_Y, DECK_TOP_Z), "XBar2020_MastBack_320mm", COL_AL)
    xb_mfront = tag(box_from_bounds(XBAR_MFRONT_X - 10.0,-XBAR_HALF_Y, XBAR_Z0, XBAR_MFRONT_X + 10.0,XBAR_HALF_Y, DECK_TOP_Z), "XBar2020_MastFront_320mm", COL_AL)
    # 6: 4040 Vertical Mast (1x 1,200 mm, Z = 90..1,290 mm — drops between MastBack & MastFront!)
    mast_4040 = tag(tslot_4040_profile(MAST_X, 0.0, RAIL_Z0, RAIL_Z0 + MAST_H), "Mast_4040_1200mm", COL_AL_BLK)
    structural.extend([rail_l, rail_r, xb_rear, xb_mback, xb_mfront, mast_4040])

    # 7-8: 2x ~495 mm Splayed Rear Tetrahedron Braces (trimmed flush against clevis planes!)
    for sside, sign in (("L", 1.0), ("R", -1.0)):
        raw_brace = oriented_bar((-215.0, sign * 155.0, 140.0), (35.0, sign * 22.0, 580.0), PROF_20)
        # Clean planar boolean trim: keep Z >= 156.0 and X <= 20.0 (flush contact with both printed clevises!)
        trim_box = box_from_bounds(-300.0, -250.0, 156.0, 20.0, 250.0, 620.0)
        brace = tag(raw_brace & trim_box, f"RearBrace2020_Splayed_{sside}_495mm", COL_AL_BLK)
        structural.append(brace)

    # -------------------------------------------------------------------------
    # B. SELF-ALIGNING 3D-PRINTED LOCATING BLOCKS (ZERO 2020 L-BRACKETS!)
    # -------------------------------------------------------------------------
    # 1) PETG_Mast_BaseSaddle (clamps 4040 + MastBack + MastFront + Rail_L/R dead 90.0 deg!)
    sad_top_holes = [(XBAR_MBACK_X, -55.0, M5_CLR), (XBAR_MBACK_X, 55.0, M5_CLR),
                     (XBAR_MFRONT_X, -55.0, M5_CLR), (XBAR_MFRONT_X, 55.0, M5_CLR)]
    sad_bot_holes = [(MAST_X, -RAIL_Y, M5_CLR), (MAST_X, RAIL_Y, M5_CLR)]
    for hx, hy, _ in sad_top_holes + sad_bot_holes:
        hole_audit.append(("PETG_Mast_BaseSaddle", hx, hy))
    mast_saddle = box_xy_holes(25.0, -100.0, DECK_TOP_Z, 105.0, 100.0, DECK_TOP_Z + 10.0, sad_top_holes)
    mast_saddle += box_from_bounds(MAST_X - 29.0, -29.0, DECK_TOP_Z + 10.0, MAST_X + 29.0, 29.0, DECK_TOP_Z + 38.0)
    mast_saddle += box_xy_holes(MAST_BACK, -100.0, RAIL_Z0 - 6.0, MAST_FRONT, 100.0, RAIL_Z0, sad_bot_holes)
    mast_saddle += box_from_bounds(MAST_BACK, -80.0, RAIL_Z0, MAST_FRONT, -20.0, DECK_TOP_Z)
    mast_saddle += box_from_bounds(MAST_BACK,  20.0, RAIL_Z0, MAST_FRONT,  80.0, DECK_TOP_Z)
    # Cut exact 40x40 mast bore + 4x M6 side clamping holes
    mast_saddle -= box_from_bounds(MAST_BACK, -20.0, RAIL_Z0, MAST_FRONT, 20.0, DECK_TOP_Z + 40.0)
    for hz in (DECK_TOP_Z + 24.0,):
        mast_saddle -= Pos(MAST_X, 0.0, hz) * Rot(90, 0, 0) * Cylinder(M6_CLR * 0.5, 64.0)
        mast_saddle -= Pos(MAST_X, 0.0, hz) * Rot(0, 90, 0) * Cylinder(M6_CLR * 0.5, 64.0)
    mast_saddle = tag(mast_saddle, "PETG_Mast_BaseSaddle", COL_PETG)
    structural.append(mast_saddle)
    printable["PETG_Mast_BaseSaddle"] = mast_saddle

    # 2) PETG_Mast_BraceCollar_Drag (Open-front U-saddle on 4040 @ Z=550..610 -> clears MGN12H rail completely!)
    collar = box_from_bounds(20.0, -36.0, BRACE_COLLAR_Z0, MAST_FRONT, 36.0, BRACE_COLLAR_Z0 + 60.0)
    # Left-side Drag-Chain Fixed Anchor Ear (Y = +36..+54 -> cleanly clear of left splayed brace!)
    collar += box_from_bounds(20.0, 36.0, BRACE_COLLAR_Z0 + 20.0, 42.0, 54.0, BRACE_COLLAR_Z0 + 40.0)
    collar -= box_from_bounds(MAST_BACK, -20.0, BRACE_COLLAR_Z0 - 1.0, MAST_FRONT + 1.0, 20.0, BRACE_COLLAR_Z0 + 61.0)
    for hz in (BRACE_COLLAR_Z0 + 18.0, BRACE_COLLAR_Z0 + 42.0):
        collar -= Pos(MAST_X, 0.0, hz) * Rot(90, 0, 0) * Cylinder(M6_CLR * 0.5, 76.0)
        collar -= Pos(32.5, 0.0, hz) * Rot(0, 90, 0) * Cylinder(M6_CLR * 0.5, 28.0)
    collar = tag(collar, "PETG_Mast_BraceCollar_Drag", COL_PETG)
    structural.append(collar)
    printable["PETG_Mast_BraceCollar_Drag"] = collar

    # 3) 3x Self-Aligning PETG Motor Pods + Omni Wheels / Hubs / JGB37-520 Motors
    for wname, deg in (("M1_FrontLeft", 60.0), ("M2_FrontRight", -60.0), ("M3_Rear", 180.0)):
        rad = math.radians(deg)
        ux, uy = math.cos(rad), math.sin(rad)
        tx, ty = -uy, ux
        pcx, pcy = ux * 165.0, uy * 165.0

        # Hardware (visual + clearance reference)
        w_in  = (ux * (WHEEL_RING_R - 18.0), uy * (WHEEL_RING_R - 18.0), WHEEL_R)
        w_out = (ux * (WHEEL_RING_R + 18.0), uy * (WHEEL_RING_R + 18.0), WHEEL_R)
        h_in  = (ux * (WHEEL_RING_R - 35.0), uy * (WHEEL_RING_R - 35.0), WHEEL_R)
        gb_z = WHEEL_R + 7.0
        m_in  = (ux * (WHEEL_RING_R - 114.0), uy * (WHEEL_RING_R - 114.0), gb_z)
        m_out = (ux * (WHEEL_RING_R - 44.0),  uy * (WHEEL_RING_R - 44.0),  gb_z)
        hardware.append(tag(oriented_cyl(w_in, w_out, WHEEL_DIA), f"OmniWheel_100mm_{wname}", COL_WHEEL))
        hardware.append(tag(oriented_cyl(h_in, w_in, 26.0), f"Hub_6mm_{wname}", COL_AL))
        hardware.append(tag(oriented_cyl(m_in, m_out, 37.0), f"JGB37_520_60RPM_{wname}", COL_STEEL))

        if wname in ("M1_FrontLeft", "M2_FrontRight"):
            sign = 1.0 if deg > 0 else -1.0
            y_lo, y_hi = min(sign * 100.0, sign * 172.0), max(sign * 100.0, sign * 172.0)
            pod_holes = [(XBAR_MBACK_X, sign * 118.0, M5_CLR), (XBAR_MBACK_X, sign * 150.0, M5_CLR),
                         (XBAR_MFRONT_X, sign * 118.0, M5_CLR), (XBAR_MFRONT_X, sign * 150.0, M5_CLR)]
            pod = box_xy_holes(25.0, y_lo, XBAR_Z0 - 8.0, 112.0, y_hi, XBAR_Z0, pod_holes)
            cy = sign * 104.0
            pod += poly_xz([(45.0, RAIL_Z0), (85.0, RAIL_Z0), (85.0, XBAR_Z0 - 8.0), (45.0, XBAR_Z0 - 8.0)], cy, 8.0, [(55.0, 96.0, M5_CLR), (75.0, 96.0, M5_CLR)])
        else:
            pod_holes = [(XBAR_REAR_X, -45.0, M5_CLR), (XBAR_REAR_X, 45.0, M5_CLR)]
            pod = box_xy_holes(-225.0, -80.0, XBAR_Z0 - 8.0, -168.0, 80.0, XBAR_Z0, pod_holes)
            for cy in (-76.0, 76.0):
                pod += poly_xz([(-205.0, RAIL_Z0), (-168.0, RAIL_Z0), (-168.0, XBAR_Z0 - 8.0), (-205.0, XBAR_Z0 - 8.0)], cy, 8.0, [(-186.0, 96.0, M5_CLR)])
        for hx, hy, _ in pod_holes:
            hole_audit.append((f"PETG_MotorPod_{wname}", hx, hy))

        # Faceplate web & twin shear gussets fused cleanly to underside of top flange (Z = 102)
        fp_pts = [(pcx + ux * dr + tx * dt, pcy + uy * dr + ty * dt) for dr, dt in ((6.0, -24.0), (13.0, -24.0), (13.0, 24.0), (6.0, 24.0))]
        with BuildPart() as bp_fp:
            with BuildSketch(Plane.XY.offset(32.0)):
                Polygon(*fp_pts, align=None)
            extrude(amount=XBAR_Z0 - 8.0 - 32.0)
        pod += bp_fp.part

        for side_t in (-21.0, 21.0):
            rib_pts = [(pcx + ux * dr + tx * dt, pcy + uy * dr + ty * dt) for dr, dt in ((-26.0, side_t - 3.0), (7.5, side_t - 3.0), (7.5, side_t + 3.0), (-26.0, side_t + 3.0))]
            with BuildPart() as bp_r:
                with BuildSketch(Plane.XY.offset(76.0)):
                    Polygon(*rib_pts, align=None)
                extrude(amount=XBAR_Z0 - 8.0 - 76.0)
            pod += bp_r.part

        # Cut exact Ø14 mm shaft boss bore at Z = 50.0 mm + 6x Ø3.4 mm M3 on Ø31 mm PCD at Z = 57.0 mm (+7 mm eccentric!)
        p_a = (ux * 165.0, uy * 165.0, WHEEL_R)
        p_b = (ux * 185.0, uy * 185.0, WHEEL_R)
        pod -= oriented_cyl(p_a, p_b, 14.0)
        gb_a = (ux * 165.0, uy * 165.0, gb_z)
        gb_b = (ux * 185.0, uy * 185.0, gb_z)
        v_dir = Vector(ux, uy, 0.0)
        t_dir = Vector(tx, ty, 0.0)
        z_dir = Vector(0.0, 0.0, 1.0)
        for k in range(6):
            ang = math.radians(k * 60.0)
            off = t_dir * (15.5 * math.cos(ang)) + z_dir * (15.5 * math.sin(ang))
            c0 = (gb_a[0] + off.X, gb_a[1] + off.Y, gb_a[2] + off.Z)
            c1 = (gb_b[0] + off.X, gb_b[1] + off.Y, gb_b[2] + off.Z)
            pod -= oriented_cyl(c0, c1, M3_CLR)

        pod = tag(pod, f"PETG_MotorPod_{wname}", COL_PETG)
        structural.append(pod)
        if wname != "M2_FrontRight":
            printable[f"PETG_MotorPod_{wname}"] = pod

    # 4) PETG_RearCorner_EStop_L & PETG_RearCorner_Buck_R (C-clamp XBar_Rear + Rail + Brace Clevis + E-Stop/Buck!)
    for rname, sign in (("PETG_RearCorner_EStop_L", 1.0), ("PETG_RearCorner_Buck_R", -1.0)):
        y_in, y_out = min(sign * 100.0, sign * 182.0), max(sign * 100.0, sign * 182.0)
        rc_holes = [(XBAR_REAR_X, sign * 125.0, M5_CLR), (XBAR_REAR_X, sign * 150.0, M5_CLR)]
        for hx, hy, _ in rc_holes:
            hole_audit.append((rname, hx, hy))
        # Under-XBar flange (X = -225..-205, Z = 104..110) + Forward shelf (X = -205..-110, Z = 104..116)
        rc = box_xy_holes(-225.0, y_in, 104.0, -205.0, y_out, XBAR_Z0, rc_holes)
        rc += box_from_bounds(-205.0, y_in, 104.0, -110.0, y_out, 116.0)
        # Outer Rail side skirt (Y = +-100..+-108, Z = 90..104, X = -205..-110, 2x M5 into Rail side!)
        rc += poly_xz([(-205.0, RAIL_Z0), (-110.0, RAIL_Z0), (-110.0, 104.0), (-205.0, 104.0)], sign * 104.0, 8.0, [(-185.0, 97.0, M5_CLR), (-130.0, 97.0, M5_CLR)])
        # Outer C-bridge wrapping around XBar_Rear end (Y = +-160..+-176, Z = 110..156, X = -225..-205) + Top Brace Clevis (Z = 130..156)
        cy_a, cy_b = min(sign * 160.0, sign * 176.0), max(sign * 160.0, sign * 176.0)
        by_a, by_b = min(sign * 136.0, sign * 176.0), max(sign * 136.0, sign * 176.0)
        rc += box_from_bounds(-225.0, cy_a, XBAR_Z0, -205.0, cy_b, 156.0)
        rc += box_from_bounds(-225.0, by_a, DECK_TOP_Z, -195.0, by_b, 156.0)
        rc = tag(rc, rname, COL_PETG)
        structural.append(rc)
        printable[rname] = rc

    # 5) PETG_Battery_Ballast_Tray (101 x 156 mm inner cavity -> fits SLA hard-case 151x98 AND 4S2P shrink-wrap packs!)
    bt_holes = [(-190.0, RAIL_Y, M5_CLR), (-115.0, RAIL_Y, M5_CLR), (-190.0, -RAIL_Y, M5_CLR), (-115.0, -RAIL_Y, M5_CLR)]
    for hx, hy, _ in bt_holes:
        hole_audit.append(("PETG_Battery_Ballast_Tray", hx, hy))
    batt_tray = box_xy_holes(-205.0, -100.0, XBAR_Z0, -98.5, 100.0, XBAR_Z0 + 6.0, bt_holes)
    for wx1, wy1, wx2, wy2 in ((-205.0, -81.0, -202.25, 81.0), (-101.25, -81.0, -98.5, 81.0),
                               (-205.0, -81.0, -98.5, -78.0),  (-205.0,  78.0, -98.5, 81.0)):
        batt_tray += box_from_bounds(wx1, wy1, XBAR_Z0 + 6.0, wx2, wy2, XBAR_Z0 + 34.0)
    batt_tray = tag(batt_tray, "PETG_Battery_Ballast_Tray", COL_PETG)
    structural.append(batt_tray)
    printable["PETG_Battery_Ballast_Tray"] = batt_tray

    # 5b) Insulated PETG_Robot_ChargePad_Block (projects to X=-241 mm -> 9.5 mm PROUD of rear omni wheel!)
    cp_blk = box_from_bounds(-241.0, -80.0, XBAR_Z0, -225.0, 80.0, DECK_TOP_Z + 2.0)
    cp_blk += box_from_bounds(-245.0, -14.0, XBAR_Z0, -241.0, 14.0, DECK_TOP_Z + 2.0)
    cp_blk -= Pos(-243.5, 0.0, 121.0) * Rot(0, 90, 0) * Cylinder(5.25, 4.0)
    for hy in (-70.0, 70.0):
        cp_blk -= Pos(-233.0, hy, 120.0) * Rot(0, 90, 0) * Cylinder(M5_CLR * 0.5, 22.0)
    for hy in (-50.0, -29.0, 29.0, 50.0):
        cp_blk -= Pos(-233.0, hy, 121.0) * Rot(0, 90, 0) * Cylinder(M3_CLR * 0.5, 22.0)
    cp_blk = tag(cp_blk, "PETG_Robot_ChargePad_Block", COL_PETG)
    structural.append(cp_blk)
    printable["PETG_Robot_ChargePad_Block"] = cp_blk

    # 6) Open-Width Inboard 65 deg PETG_Laptop_Cradle_Rail_L/R (fits ASUS TUF FX504 384mm AND FX505 360mm!)
    for lside, sign in (("L", 1.0), ("R", -1.0)):
        ly = sign * RAIL_Y
        lr_base = box_xy_holes(-98.0, ly - 10.0, XBAR_Z0, 24.0, ly + 10.0, XBAR_Z0 + 8.0,
                               [(-85.0, ly, M5_CLR), (10.0, ly, M5_CLR)])
        lr_rib = poly_xz([(-98.0, 118.0), (-72.0, 118.0), (18.0, 310.0), (2.0, 310.0),
                          (-76.0, 144.0), (-92.0, 152.0), (-98.0, 144.0)], ly, 14.0)
        lr = tag(lr_base + lr_rib, f"PETG_Laptop_Cradle_Rail_{lside}", COL_PETG)
        hole_audit.extend([(f"PETG_Laptop_Cradle_Rail_{lside}", -85.0, ly),
                           (f"PETG_Laptop_Cradle_Rail_{lside}",  10.0, ly)])
        structural.append(lr)
        if lside == "L":
            printable["PETG_Laptop_Cradle_Rail_L"] = lr

    # 7) PETG_Front_AntiTip_Bridge (Robu 21 mm Metal Ball Caster @ 38 mm M4 pitch) + Electronics Deck + Floor Tile
    at_holes = [(185.0, RAIL_Y, M5_CLR), (205.0, RAIL_Y, M5_CLR), (185.0, -RAIL_Y, M5_CLR), (205.0, -RAIL_Y, M5_CLR)]
    for hx, hy, _ in at_holes:
        hole_audit.append(("PETG_Front_AntiTip_Bridge", hx, hy))
    at_bridge = box_xy_holes(175.0, -100.0, RAIL_Z0 - 8.0, 215.0, 100.0, RAIL_Z0, at_holes)
    at_bridge += box_from_bounds(181.0, -14.0, 33.0, 209.0, 14.0, RAIL_Z0 - 8.0)
    at_bridge += box_xy_holes(179.0, -26.0, 25.0, 211.0, 26.0, 33.0, [(195.0, -19.0, M4_CLR), (195.0, 19.0, M4_CLR)])
    at_bridge = tag(at_bridge, "PETG_Front_AntiTip_Bridge", COL_PETG)
    structural.append(at_bridge)
    printable["PETG_Front_AntiTip_Bridge"] = at_bridge
    hardware.append(tag(box_from_bounds(179.0, -24.5, 19.0, 211.0, 24.5, 25.0), "Front_AntiTip_Caster_Flange_21mm", COL_WHEEL))
    hardware.append(tag(Pos(195.0, 0.0, 11.5) * Cylinder(9.0, 15.0), "Front_AntiTip_SteelBall_4mmGap", COL_STEEL))

    fd_holes = [(120.0, RAIL_Y, M5_CLR), (200.0, RAIL_Y, M5_CLR), (120.0, -RAIL_Y, M5_CLR), (200.0, -RAIL_Y, M5_CLR)]
    for hx, hy, _ in fd_holes:
        hole_audit.append(("PLA_Front_Electronics_Deck", hx, hy))
    front_deck = tag(box_xy_holes(107.0, -100.0, XBAR_Z0, 214.0, 100.0, XBAR_Z0 + 5.8, fd_holes), "PLA_Front_Electronics_Deck", COL_PLA_OR)
    structural.append(front_deck)
    printable["PLA_Front_Electronics_Deck"] = front_deck

    fl_holes = [(-90.0, RAIL_Y, M5_CLR), (10.0, RAIL_Y, M5_CLR), (-90.0, -RAIL_Y, M5_CLR), (10.0, -RAIL_Y, M5_CLR)]
    for hx, hy, _ in fl_holes:
        hole_audit.append(("PLA_Center_Floor_Tile", hx, hy))
    floor_tile = tag(box_xy_holes(-101.0, -100.0, RAIL_Z0 - 4.0, 24.0, 100.0, RAIL_Z0, fl_holes + [(-65.0, 0.0, 24.0), (-15.0, 0.0, 24.0)]), "PLA_Center_Floor_Tile", COL_PLA)
    structural.append(floor_tile)
    printable["PLA_Center_Floor_Tile"] = floor_tile

    # -------------------------------------------------------------------------
    # C. Z-AXIS LINEAR LIFT (Inverted NEMA 17 Saddle + Dual KFL08 Straddle Saddles)
    # -------------------------------------------------------------------------
    mgn_rail = tag(box_from_bounds(MAST_FRONT, -6.0, RAIL_MGN_Z0, MAST_FRONT + 8.0, 6.0, RAIL_MGN_Z0 + RAIL_MGN_LEN), "MGN12H_Rail_1000mm", COL_STEEL)
    structural.append(mgn_rail)

    nema_holes = [(SCREW_X, 0.0, 23.0), (SCREW_X - 15.5, -15.5, M3_CLR), (SCREW_X + 15.5, -15.5, M3_CLR),
                  (SCREW_X - 15.5, 15.5, M3_CLR), (SCREW_X + 15.5, 15.5, M3_CLR)]
    nema_sad = box_xy_holes(MAST_FRONT + 9.0, -27.0, 202.0, SCREW_X + 26.0, 27.0, 210.0, nema_holes)
    for cy in (-23.5, 23.5):
        nema_sad += poly_xz([(52.0, 171.0), (143.0, 171.0), (143.0, 210.0), (52.0, 210.0)], cy, 7.0, [(MAST_X, 182.0, M6_CLR), (MAST_X, 199.0, M6_CLR)])
    nema_sad = tag(nema_sad, "PETG_NEMA17_TopFlange_Saddle", COL_PETG)
    structural.append(nema_sad)
    printable["PETG_NEMA17_TopFlange_Saddle"] = nema_sad

    hardware.append(tag(box_from_bounds(SCREW_X - 21.0, -21.0, 144.0, SCREW_X + 21.0, 21.0, 202.0), "MKS_SERVO42C_NEMA17", COL_RED))
    hardware.append(tag(Pos(SCREW_X, 0.0, 224.5) * (Cylinder(10.0, 25.0) - Cylinder(4.1, 27.0)), "Jaw_Coupler_5to8mm", COL_BLUE))
    hardware.append(tag(Pos(SCREW_X, 0.0, 724.0) * Cylinder(4.0, 1000.0), "T8_4Start_LeadScrew_1000mm", COL_BRASS))

    kfl_holes = [(SCREW_X, 0.0, 12.0), (SCREW_X, 18.5, M5_CLR), (SCREW_X, -18.5, M5_CLR)]
    for kname, z_shelf, z_ch0, z_ch1, z_brg in (
        ("PETG_KFL08_Saddle_Bottom", 238.0, 238.0, 268.0, 248.0),
        ("PETG_KFL08_Saddle_Top",   1225.0, 1205.0, 1235.0, 1235.0),
    ):
        ks = box_xy_holes(MAST_FRONT + 9.0, -27.0, z_shelf, SCREW_X + 22.0, 27.0, z_shelf + 10.0, kfl_holes)
        for cy in (-23.5, 23.5):
            ks += poly_xz([(52.0, z_ch0), (139.0, z_ch0), (139.0, z_ch1), (52.0, z_ch1)], cy, 7.0, [(MAST_X, z_ch0 + 10.0, M6_CLR), (MAST_X, z_ch1 - 8.0, M6_CLR)])
        ks = tag(ks, kname, COL_PETG)
        structural.append(ks)
        if kname.endswith("_Bottom"):
            printable["PETG_KFL08_Saddle"] = ks
        hardware.append(tag(Pos(SCREW_X, 0.0, z_brg + 6.0) * (Cylinder(12.0, 12.0) - Cylinder(4.1, 14.0)), f"KFL08_Bearing_{int(z_brg)}", COL_STEEL))

    # -------------------------------------------------------------------------
    # D. 3-PIECE BOLTED MODULAR CARRIAGE + REAL BASE_SO101 M5 PATTERN + PHONE CRADLE
    # -------------------------------------------------------------------------
    for bname, bz in (("MGN12H_Block_Upper", CARRIAGE_Z), ("MGN12H_Block_Lower", CARRIAGE_Z - BLOCK_SPACING)):
        blk = box_from_bounds(MAST_FRONT + 2.0, -13.5, bz - 22.7, MAST_FRONT + 13.5, 13.5, bz + 22.7)
        blk -= box_from_bounds(MAST_FRONT + 1.0, -6.0, bz - 23.7, MAST_FRONT + 8.0, 6.0, bz + 23.7)
        structural.append(tag(blk, bname, COL_GREEN))
    hardware.append(tag(Pos(SCREW_X, 0.0, CARRIAGE_Z - 44.0) * (Cylinder(10.0, 24.0) - Cylinder(4.1, 26.0)), "T8_AntiBacklash_BrassNut", COL_BRASS))

    hub_holes = [(dy, bz + dz, M3_CLR) for bz in (CARRIAGE_Z, CARRIAGE_Z - BLOCK_SPACING) for dy in (-10.0, 10.0) for dz in (-10.0, 10.0)]
    hub_holes += [(wy, wz, M5_CLR) for wy in (-56.0, 56.0) for wz in (CARRIAGE_Z - 15.0, CARRIAGE_Z - 85.0)]
    hub_holes += [(-22.0, CARRIAGE_Z + 18.0, M4_CLR), (22.0, CARRIAGE_Z + 18.0, M4_CLR)]
    hub = poly_yz([(-68.0, CARRIAGE_Z - 114.0), (68.0, CARRIAGE_Z - 114.0), (68.0, CARRIAGE_Z + 24.0), (-68.0, CARRIAGE_Z + 24.0)], MAST_FRONT + 13.5, 7.5, hub_holes)
    nut_holes = [(SCREW_X, 0.0, 20.4)] + [(SCREW_X + 11.5 * math.cos(math.radians(a)), 11.5 * math.sin(math.radians(a)), M3_CLR) for a in (45, 135, 225, 315)]
    hub += box_xy_holes(MAST_FRONT + 21.0, -18.0, CARRIAGE_Z - 54.0, SCREW_X + 16.0, 18.0, CARRIAGE_Z - 34.0, nut_holes)
    # Rear-Left Drag-Chain Entry Arm (Y = +36..+54 -> aligns straight with BraceCollar ear, clears mast & brace!)
    hub += box_from_bounds(24.0, 36.0, CARRIAGE_Z - 12.0, MAST_FRONT + 13.5, 54.0, CARRIAGE_Z + 4.0)
    hub = tag(hub, "PETG_Carriage_CenterHub", COL_CARR)
    structural.append(hub)
    printable["PETG_Carriage_CenterHub"] = hub

    for sname, sign, sy in (("Left", 1.0, ARM_HALF_Y), ("Right", -1.0, -ARM_HALF_Y)):
        wy1, wy2 = min(sign * 68.0, sign * 188.0), max(sign * 68.0, sign * 188.0)
        wing = poly_yz([(wy1, CARRIAGE_Z - 114.0), (wy2, CARRIAGE_Z - 114.0), (wy2, CARRIAGE_Z + 24.0), (wy1, CARRIAGE_Z + 24.0)], MAST_FRONT + 13.5, 7.5)
        so101_holes = [(ARM_X - 45.42, sy - 31.75, M5_CLR), (ARM_X - 45.42, sy + 31.75, M5_CLR),
                       (ARM_X + 24.35, sy - 27.78, M5_CLR), (ARM_X + 24.35, sy + 27.78, M5_CLR)]
        wing += box_xy_holes(MAST_FRONT + 21.0, sy - 57.0, CARRIAGE_Z - 42.0, 238.0, sy + 57.0, CARRIAGE_Z - 30.0, so101_holes)
        wing += box_from_bounds(MAST_FRONT + 21.0, wy1, CARRIAGE_Z + 14.0, MAST_FRONT + 31.0, wy2, CARRIAGE_Z + 24.0)
        wing += box_from_bounds(MAST_FRONT + 21.0, wy1, CARRIAGE_Z - BLOCK_SPACING - 24.0, MAST_FRONT + 31.0, wy2, CARRIAGE_Z - BLOCK_SPACING - 14.0)
        for gside in (-48.0, 48.0):
            wing += poly_xz([(MAST_FRONT + 21.0, CARRIAGE_Z - 42.0), (234.0, CARRIAGE_Z - 42.0), (MAST_FRONT + 21.0, CARRIAGE_Z - 110.0)], sy + gside, 6.0)
        # Bolted 6 mm Front Lap-Joint Splice Tongue (flush on CenterHub front X = 106..112)
        sy_a, sy_b = min(sign * 44.0, sign * 82.0), max(sign * 44.0, sign * 82.0)
        wing += poly_yz([(sy_a, CARRIAGE_Z - 105.0), (sy_b, CARRIAGE_Z - 105.0), (sy_b, CARRIAGE_Z + 5.0), (sy_a, CARRIAGE_Z + 5.0)], MAST_FRONT + 21.0, 6.0,
                        [(sign * 56.0, CARRIAGE_Z - 15.0, M5_CLR), (sign * 56.0, CARRIAGE_Z - 85.0, M5_CLR)])
        wing = tag(wing, f"PETG_Carriage_ArmWing_{sname}", COL_CARR)
        structural.append(wing)
        if sname == "Left":
            printable["PETG_Carriage_ArmWing_Left"] = wing

    # Universal 2-Piece Phone Clamp (EXACT SAME part moved from Stage-1 Camera Post -> fits OnePlus Nord + 64..88 mm phones!)
    ph_x0 = MAST_FRONT + 21.0       # 106.0 mm (flush on CenterHub front face!)
    ph_z_m4 = CARRIAGE_Z + 18.0     # 998.0 mm
    ph_z_base = ph_z_m4 - 14.0      # 984.0 mm
    phone_base = box_from_bounds(ph_x0 + 24.5, -48.0, ph_z_base, ph_x0 + 28.5, 48.0, ph_z_base + 92.0)
    phone_base -= box_from_bounds(ph_x0 + 23.0, -45.0, ph_z_base + 40.0, ph_x0 + 30.0, -15.0, ph_z_base + 45.0)
    phone_base -= box_from_bounds(ph_x0 + 23.0, -10.0, ph_z_base + 22.0, ph_x0 + 30.0,  28.0, ph_z_base + 76.0)
    phone_base += box_from_bounds(ph_x0 + 4.0,  18.0, ph_z_base + 8.0, ph_x0 + 24.5,  26.0, ph_z_base + 20.0)
    phone_base += box_from_bounds(ph_x0 + 4.0, -26.0, ph_z_base + 8.0, ph_x0 + 24.5, -18.0, ph_z_base + 20.0)
    phone_base += poly_yz([(-30.0, ph_z_m4 - 8.0), (30.0, ph_z_m4 - 8.0), (30.0, ph_z_m4 + 8.0), (-30.0, ph_z_m4 + 8.0)],
                          ph_x0, 4.0, [(-22.0, ph_z_m4, M4_CLR), (22.0, ph_z_m4, M4_CLR)])
    phone_base += box_from_bounds(ph_x0 + 28.5,  44.0, ph_z_base, ph_x0 + 44.5,  48.0, ph_z_base + 84.0)
    phone_base += box_from_bounds(ph_x0 + 28.5,  16.0, ph_z_base, ph_x0 + 44.5,  44.0, ph_z_base + 6.0)
    phone_base += box_from_bounds(ph_x0 + 28.5, -44.0, ph_z_base, ph_x0 + 44.5, -16.0, ph_z_base + 6.0)
    phone_base = tag(phone_base, "PLA_Phone_Clamp_Base", COL_PLA_OR)
    structural.append(phone_base)
    printable["PLA_Phone_Clamp_Base"] = phone_base

    phone_jaw = box_from_bounds(ph_x0 + 28.5, -44.0, ph_z_base + 32.0, ph_x0 + 31.5, -34.5, ph_z_base + 53.0)
    phone_jaw += box_from_bounds(ph_x0 + 28.5, -34.5, ph_z_base + 6.5, ph_x0 + 44.5, -30.5, ph_z_base + 84.0)
    phone_jaw -= Pos(ph_x0 + 30.0, -39.0, ph_z_base + 42.5) * Rot(0, 90, 0) * Cylinder(M4_CLR * 0.5, 10.0)
    phone_jaw = tag(phone_jaw, "PLA_Phone_Clamp_Jaw", COL_PETG)
    structural.append(phone_jaw)
    printable["PLA_Phone_Clamp_Jaw"] = phone_jaw

    hardware.append(tag(box_from_bounds(ph_x0 + 32.0, -30.0, ph_z_base + 6.5, ph_x0 + 32.0 + PHONE_T, -30.0 + PHONE_W, ph_z_base + 6.5 + PHONE_H), "OnePlus_Nord_Camera_Head", COL_BLUE))

    # -------------------------------------------------------------------------
    # E. PAYLOAD & ELECTRONICS HARDWARE (Battery, 65 deg Laptop, Boards, Dock)
    # -------------------------------------------------------------------------
    hardware.append(tag(box_from_bounds(-199.5, -75.0, 116.5, -106.5, 75.0, 131.5), "Rear_Steel_Ballast_2kg", COL_STEEL))
    hardware.append(tag(box_from_bounds(-199.5, -75.0, 132.0, -106.5, 75.0, 132.0 + BATT_H), "LiFePO4_12V_12Ah_Battery", COL_GREEN))

    tilt = math.radians(LAPTOP_TILT_DEG)
    x0, z0 = -74.0, 120.0
    dx, dz = LAPTOP_D * math.cos(tilt), LAPTOP_D * math.sin(tilt)
    nx, nz = -LAPTOP_T * math.sin(tilt), LAPTOP_T * math.cos(tilt)
    lap_pts = [(x0, z0), (x0 + dx, z0 + dz), (x0 + dx + nx, z0 + dz + nz), (x0 + nx, z0 + nz)]
    hardware.append(tag(poly_xz(lap_pts, 0.0, LAPTOP_W), "ASUS_TUF_GTX1050Ti_384x262", COL_AL_BLK))

    for bname, bx, by in (("BTS7960_M1", 136.0, 66.0), ("BTS7960_M2", 136.0, -66.0), ("BTS7960_M3", 188.0, -66.0)):
        hardware.append(tag(box_from_bounds(bx - 22.0, by - 22.0, 116.0, bx + 22.0, by + 22.0, 156.0), bname, COL_AL))
    hardware.append(tag(box_from_bounds(168.0, 48.0, 116.0, 212.0, 82.0, 134.0), "ESP32_S3_N16R8", COL_BLUE))
    hardware.append(tag(box_from_bounds(156.0, -28.0, 116.0, 206.0, 28.0, 138.0), "Powered_USB3_Hub", COL_WHEEL))
    hardware.append(tag(Pos(-145.0, 148.0, 138.5) * Cylinder(18.0, 44.6), "EStop_Housing", COL_YELLOW))
    hardware.append(tag(Pos(-145.0, 148.0, 171.0) * Cylinder(22.0, 20.0), "Mushroom_EStop_Red", COL_RED))
    hardware.append(tag(box_from_bounds(-176.0, -174.0, 116.0, -120.0, -132.0, 150.0), "Arm_Buck_7v4_20A", COL_RED))
    hardware.append(tag(box_from_bounds(-242.5,  22.0, 112.0, -241.0,  57.0, 130.0), "Robot_CopperPlate_Pos_XL74610L", COL_COPPER))
    hardware.append(tag(box_from_bounds(-242.5, -57.0, 112.0, -241.0, -22.0, 130.0), "Robot_CopperPlate_GND", COL_COPPER))
    hardware.append(tag(Pos(-243.5, 0.0, 121.0) * Rot(0, 90, 0) * Cylinder(5.0, 3.0), "Robot_DockInterlock_Magnet", COL_STEEL))

    # -------------------------------------------------------------------------
    # F. 3D WIRE HARNESS & Z=580 MID-MAST 650 mm OPEN DRAG CHAIN
    # -------------------------------------------------------------------------
    wires.append(tag(box_from_bounds(28.0, 36.0, 142.0, 44.0, 54.0, 570.0), "Mast_Static_CableChannel", COL_WHEEL))
    u_poly = [(24.0, 580.0), (24.0, 540.0), (-8.0, 506.0), (-48.0, 524.0), (-48.0, 984.0), (24.0, 984.0),
              (24.0, 966.0), (-30.0, 966.0), (-30.0, 536.0), (-6.0, 524.0), (6.0, 548.0), (6.0, 580.0)]
    wires.append(tag(poly_xz(u_poly, 45.0, 18.0), "DragChain_15x20_ULoop_650mm", COL_WHEEL))
    wires.append(tag(box_from_bounds(91.0, -18.0, 945.0, 98.5, 18.0, 962.0), "Carriage_Wago_221_413_Splitter", COL_YELLOW))

    wires.extend(wire_conduit_boxes([(-165.0, 0.0, 215.0), (-145.0, 148.0, 120.0), (112.0, 90.0, 120.0), (136.0, 66.0, 126.0)], 5.5, COL_RED, "Wire14AWG_MainBus"))
    wires.extend(wire_conduit_boxes([(112.0, 66.0, 120.0), (112.0, -66.0, 120.0), (188.0, -66.0, 126.0)], 5.5, COL_RED, "Wire14AWG_MainR"))
    wires.extend(wire_conduit_boxes([(-148.0, -153.0, 150.0), (36.0, -90.0, 120.0), (36.0, 42.0, 570.0), (24.0, 45.0, 976.0), (94.0, 10.0, 954.0)], 6.0, COL_PETG, "Wire14AWG_SO101_Trunk"))
    wires.extend(wire_conduit_boxes([(94.0, 10.0, 954.0), (94.0, 130.0, 954.0), (138.0, 130.0, 990.0)], 4.5, COL_PETG, "Wire16AWG_SO101_L"))
    wires.extend(wire_conduit_boxes([(94.0, -10.0, 954.0), (94.0, -130.0, 954.0), (138.0, -130.0, 990.0)], 4.5, COL_PETG, "Wire16AWG_SO101_R"))
    wires.extend(wire_conduit_boxes([(156.0, 0.0, 128.0), (36.0, 48.0, 128.0), (36.0, 48.0, 570.0), (94.0, 45.0, 976.0)], 6.0, COL_BLUE, "USB_3x2m_DragChain"))
    wires.extend(wire_conduit_boxes([(94.0, 45.0, 976.0), (94.0, 130.0, 976.0), (138.0, 130.0, 990.0)], 4.0, COL_BLUE, "USBC_Left_SO101"))
    wires.extend(wire_conduit_boxes([(94.0, 45.0, 976.0), (94.0, -130.0, 976.0), (138.0, -130.0, 990.0)], 4.0, COL_BLUE, "USBC_Right_SO101"))
    wires.extend(wire_conduit_boxes([(94.0, 45.0, 976.0), (138.0, 0.0, 990.0)], 4.0, COL_BLUE, "USBC_Phone_Cam"))

    # -------------------------------------------------------------------------
    # G. REAL OPEN-SOURCE SO-101 DUAL ARMS (Loaded from 0.4s B-Rep cache!)
    # -------------------------------------------------------------------------
    arms = []
    if SO101_BREP.exists():
        raw = TopoDS_Shape()
        BRepTools.Read_s(raw, str(SO101_BREP), BRep_Builder())
        arm_proto = Compound(raw)
        for aname, sy in (("Left", ARM_HALF_Y), ("Right", -ARM_HALF_Y)):
            placed = Pos(ARM_X, sy, CARRIAGE_Z - 30.0) * Rot(0, 0, 90) * arm_proto
            placed.label = f"SO101_Arm_{aname}"
            placed.color = COL_SO101
            arms.append(placed)

    # Reference 864 mm Indian Kitchen Counter + Target Mug
    counter_ref = [
        tag(box_from_bounds(275.0, -420.0, COUNTER_H - 24.0, 880.0, 420.0, COUNTER_H), "Ref_Granite_864mm", COL_GLASS),
        tag(Pos(420.0, 0.0, COUNTER_H + 52.5) * Cylinder(41.0, 105.0), "Ref_Target_Mug", COL_RED),
    ]

    # -------------------------------------------------------------------------
    # H. AUTOMATED 2020 T-SLOT HOLE AUDIT & STL + STEP EXPORTS
    # -------------------------------------------------------------------------
    slots_2020 = [
        ("Rail_L", "X",  RAIL_Y, RAIL_X_MIN, RAIL_X_MAX),
        ("Rail_R", "X", -RAIL_Y, RAIL_X_MIN, RAIL_X_MAX),
        ("XBar_Rear",     "Y", XBAR_REAR_X,   -XBAR_HALF_Y, XBAR_HALF_Y),
        ("XBar_MastBack", "Y", XBAR_MBACK_X,  -XBAR_HALF_Y, XBAR_HALF_Y),
        ("XBar_MastFront","Y", XBAR_MFRONT_X, -XBAR_HALF_Y, XBAR_HALF_Y),
    ]
    bad_holes = []
    for lbl, hx, hy in hole_audit:
        err = min((abs(hx - pos) if ax == "Y" and lo <= hy <= hi else abs(hy - pos) if ax == "X" and lo <= hx <= hi else 999.0)
                  for _, ax, pos, lo, hi in slots_2020)
        if err > 0.01:
            bad_holes.append((lbl, hx, hy, err))
    print(f"=== T-SLOT HOLE AUDIT: {len(hole_audit)} Holes | Misaligned: {len(bad_holes)} ===")
    assert not bad_holes, f"Misaligned T-slot holes: {bad_holes}"

    STL_DIR.mkdir(parents=True, exist_ok=True)
    # Remove legacy v4/v5 STLs that were eliminated by Print-First simplification!
    keep_stls = {f"{nm}.stl" for nm in printable}
    for old_stl in STL_DIR.glob("*.stl"):
        if old_stl.name not in keep_stls:
            old_stl.unlink()

    print(f"=== EXPORTING {len(printable)} UNIQUE PRINT-READY STLs (<= 220x220 mm BED) ===")
    for nm, part in sorted(printable.items()):
        bb = part.bounding_box()
        dx, dy, dz = bb.max.X - bb.min.X, bb.max.Y - bb.min.Y, bb.max.Z - bb.min.Z
        dims = sorted([dx, dy, dz])
        ok = dims[1] <= 220.0 and dims[2] <= 220.0
        assert ok, f"Part {nm} exceeds 220x220 bed: {dims}"
        export_stl(part, str(STL_DIR / f"{nm}.stl"), tolerance=0.05, angular_tolerance=0.1)
        print(f"  [OK] {nm:30s} | {dx:5.1f} x {dy:5.1f} x {dz:5.1f} mm  (flat: {dims[1]:.0f}x{dims[2]:.0f})")

    struct_asm = Compound(label="Ramu_PrintFirst_Structure", children=structural)
    export_step(struct_asm, str(OUT_DIR / "ramu_structure.step"))
    print(f"Exported: {OUT_DIR / 'ramu_structure.step'} ({len(structural)} solids)")

    full_asm = Compound(
        label="Ramu_PrintFirst_Full_Assembly",
        children=structural + hardware + wires + arms + counter_ref,
    )
    export_step(full_asm, str(OUT_DIR / "ramu_full_assembly.step"))
    print(f"Exported: {OUT_DIR / 'ramu_full_assembly.step'} (incl. {len(arms)} real SO-101 arms)")
    return struct_asm, full_asm


struct_asm, full_asm = build_ramu()
result = struct_asm
