#!/usr/bin/env python3
"""
Ramu — Stage 1: Autonomous Locomotion, Camera Localization & Auto-Docking Base (Build123d)

BUILD STAGE 1 FIRST -> UPGRADE TO STAGE 2 (MAST + DUAL SO-101 ARMS) WITH ZERO WASTED PARTS:
- ONLY 5 straight 2020 aluminium bars (4 rough cuts from 2x 1 m bars — +-10 mm error ok!):
    1) 2x 440 mm Bottom Rails (1x 1 m bar)
    2) 3x 320 mm Stacked Crossbars (1x 1 m bar cut in thirds)
- ZERO 4040 mast, ZERO braces, ZERO Z-axis/stepper/rail/lead-screw, ZERO Arm Buck, ZERO ballast needed yet!
- PETG_Mast_BaseSaddle stays installed from Day 1 (locks frame dead 90 deg square) and holds the
  bolt-in PETG_Stage1_Camera_Post (212 mm tall, fits 220x220 bed!) mounting the phone clamp
  (reused on the Z-carriage in Stage 2). The OnePlus Nord on that post is the only dock camera.
- No laptop on the robot and no rear webcam. Docking is rear-first into the printed zero-volt wall dock.
- Exports (relative to this script's directory):
    1) ramu_stage1_structure.step (robot structure only)
    2) ramu_stage1_full.step      (full color base + dock + ArUco card + wires)
    3) stl_stage1/*.stl            (print-ready STLs <= 220 mm, including the wall dock)
"""

import math
from pathlib import Path

from build123d import (
    Box,
    BuildPart,
    BuildSketch,
    Circle,
    Color,
    Compound,
    Cylinder,
    Plane,
    Polygon,
    Pos,
    Rot,
    Vector,
    export_step,
    export_stl,
    extrude,
)

# =============================================================================
# 1. PARAMETRIC DIMENSIONS (Stage-1 Base — 100% Compatible with Stage-2 Mast!)
# =============================================================================
OUT_DIR = Path(__file__).resolve().parent
STL_DIR = OUT_DIR / "stl_stage1"

WHEEL_DIA = 100.0
WHEEL_R = WHEEL_DIA * 0.5         # 50.0 mm
WHEEL_RING_R = 215.0
RAIL_Z0 = 90.0                    # Bottom 2020 rails Z = 90..110 mm
XBAR_Z0 = 110.0                   # Stacked 2020 crossbars Z = 110..130 mm
DECK_TOP_Z = 130.0
RAIL_Y = 90.0                     # Rail centerlines Y = +-90 mm
RAIL_X_MIN, RAIL_X_MAX = -225.0, 215.0  # 440 mm rails (2x from 1 m bar)
XBAR_HALF_Y = 160.0               # 320 mm crossbars (3x from 1 m bar)
XBAR_REAR_X = -215.0              # X = -225..-205
XBAR_MBACK_X = 35.0               # X = 25..45
XBAR_MFRONT_X = 95.0              # X = 85..105
MAST_X = 65.0                     # Future 4040 Mast socket center (X = 45..85)
MAST_BACK, MAST_FRONT = 45.0, 85.0

M3_CLR, M4_CLR, M5_CLR, M6_CLR = 3.4, 4.4, 5.4, 6.5

PHONE_W, PHONE_H, PHONE_T = 73.3, 158.3, 8.2       # OnePlus Nord (universal clamp fits 64..88 mm wide, 7..15 mm thick!)
BATT_H = 100.0

# Stage-1 Camera Post (212 mm tall <= 220 bed). Phone clamp bolts to the top; no laptop under it.
CAM_POST_Z0 = 148.0               # Engages 20 mm inside PETG_Mast_BaseSaddle sleeve (Z=130..168)
CAM_POST_Z1 = 360.0               # Total height = 212 mm (fits 220x220 bed!)

# Visual Palette
COL_AL     = Color(0.76, 0.79, 0.83)
COL_AL_BLK = Color(0.18, 0.20, 0.23)
COL_PETG   = Color(0.95, 0.44, 0.12)
COL_PLA    = Color(0.24, 0.28, 0.34)
COL_PLA_OR = Color(0.95, 0.62, 0.16)
COL_STEEL  = Color(0.55, 0.58, 0.62)
COL_COPPER = Color(0.80, 0.42, 0.22)
COL_WHEEL  = Color(0.10, 0.12, 0.15)
COL_GREEN  = Color(0.16, 0.72, 0.36)
COL_RED    = Color(0.86, 0.20, 0.20)
COL_YELLOW = Color(0.96, 0.80, 0.14)
COL_BLUE   = Color(0.18, 0.62, 0.96)
COL_WHITE  = Color(0.94, 0.96, 0.98)


# =============================================================================
# 2. GEOMETRY HELPERS
# =============================================================================
def box_from_bounds(x1, y1, z1, x2, y2, z2):
    cx, cy, cz = 0.5 * (x1 + x2), 0.5 * (y1 + y2), 0.5 * (z1 + z2)
    return Pos(cx, cy, cz) * Box(abs(x2 - x1), abs(y2 - y1), abs(z2 - z1))


def box_xy_holes(x1, y1, z1, x2, y2, z2, holes=()):
    part = box_from_bounds(x1, y1, z1, x2, y2, z2)
    h = abs(z2 - z1) + 2.0
    cz = 0.5 * (z1 + z2)
    for hx, hy, dia in holes:
        part -= Pos(hx, hy, cz) * Cylinder(dia * 0.5, h)
    return part


def poly_xz(pts_xz, y_center, width_y, holes_xz=()):
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ.offset(-y_center)):
            Polygon(*pts_xz, align=None)
        extrude(amount=width_y * 0.5, both=True)
    part = bp.part
    for hx, hz, dia in holes_xz:
        part -= Pos(hx, y_center, hz) * Rot(90, 0, 0) * Cylinder(dia * 0.5, width_y + 2.0)
    return part


def poly_yz(pts_yz, x_start, thickness_x, holes_yz=()):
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


def wire_conduit_boxes(pts_mm, width_mm, color, name_prefix):
    hw = width_mm * 0.5
    out = []
    for idx in range(len(pts_mm) - 1):
        x0, y0, z0 = pts_mm[idx]
        x1, y1, z1 = pts_mm[idx + 1]
        b = box_from_bounds(min(x0, x1) - hw, min(y0, y1) - hw, min(z0, z1) - hw,
                            max(x0, x1) + hw, max(y0, y1) + hw, max(z0, z1) + hw)
        b.label = f"{name_prefix}_{idx}"
        b.color = color
        out.append(b)
    return out


def tag(shape, name, color):
    shape.label = name
    shape.color = color
    return shape


# =============================================================================
# 3. BUILD STAGE-1 AUTONOMOUS BASE + CAMERA LOCALIZATION + ZERO-VOLT DOCK
# =============================================================================
def build_stage1():
    structural = []
    printable = {}
    hardware = []
    wires = []
    dock_parts = []
    hole_audit = []

    # -------------------------------------------------------------------------
    # A. ONLY 5 STRAIGHT 2020 BARS (4 ROUGH CUTS FROM 2x 1 m STOCK!)
    # -------------------------------------------------------------------------
    rail_l = tag(box_from_bounds(RAIL_X_MIN,  80.0, RAIL_Z0, RAIL_X_MAX, 100.0, XBAR_Z0), "Rail2020_Left_440mm", COL_AL)
    rail_r = tag(box_from_bounds(RAIL_X_MIN,-100.0, RAIL_Z0, RAIL_X_MAX, -80.0, XBAR_Z0), "Rail2020_Right_440mm", COL_AL)
    xb_rear   = tag(box_from_bounds(XBAR_REAR_X - 10.0,  -XBAR_HALF_Y, XBAR_Z0, XBAR_REAR_X + 10.0,  XBAR_HALF_Y, DECK_TOP_Z), "XBar2020_Rear_320mm", COL_AL)
    xb_mback  = tag(box_from_bounds(XBAR_MBACK_X - 10.0, -XBAR_HALF_Y, XBAR_Z0, XBAR_MBACK_X + 10.0, XBAR_HALF_Y, DECK_TOP_Z), "XBar2020_MastBack_320mm", COL_AL)
    xb_mfront = tag(box_from_bounds(XBAR_MFRONT_X - 10.0,-XBAR_HALF_Y, XBAR_Z0, XBAR_MFRONT_X + 10.0,XBAR_HALF_Y, DECK_TOP_Z), "XBar2020_MastFront_320mm", COL_AL)
    structural.extend([rail_l, rail_r, xb_rear, xb_mback, xb_mfront])

    # -------------------------------------------------------------------------
    # B. STAGE-2-READY PETG_Mast_BaseSaddle + STAGE-1 BOLT-IN CAMERA POST!
    # -------------------------------------------------------------------------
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
    mast_saddle -= box_from_bounds(MAST_BACK, -20.0, RAIL_Z0, MAST_FRONT, 20.0, DECK_TOP_Z + 40.0)
    mast_saddle -= Pos(MAST_X, 0.0, DECK_TOP_Z + 24.0) * Rot(90, 0, 0) * Cylinder(M6_CLR * 0.5, 64.0)
    mast_saddle -= Pos(MAST_X, 0.0, DECK_TOP_Z + 24.0) * Rot(0, 90, 0) * Cylinder(M6_CLR * 0.5, 64.0)
    mast_saddle = tag(mast_saddle, "PETG_Mast_BaseSaddle", COL_PETG)
    structural.append(mast_saddle)
    printable["PETG_Mast_BaseSaddle"] = mast_saddle

    # PETG_Stage1_Camera_Post (212 mm tall <= 220 bed! Plugs into Mast_BaseSaddle socket, removed in Stage 2!)
    cam_post = box_from_bounds(MAST_BACK, -20.0, CAM_POST_Z0, MAST_FRONT, 20.0, CAM_POST_Z1)
    # Collar flange resting flush atop Mast_BaseSaddle sleeve at Z = 168..174
    cam_post += box_from_bounds(MAST_X - 29.0, -29.0, DECK_TOP_Z + 38.0, MAST_X + 29.0, 29.0, DECK_TOP_Z + 44.0)
    # Front universal M4 Phone Mount Boss (exact same 44 mm M4 hole spacing as Stage-2 CenterHub!)
    cam_post += poly_yz([(-30.0, CAM_POST_Z1 - 24.0), (30.0, CAM_POST_Z1 - 24.0),
                         (30.0, CAM_POST_Z1),        (-30.0, CAM_POST_Z1)],
                        MAST_FRONT, 7.0, [(-22.0, CAM_POST_Z1 - 12.0, M4_CLR), (22.0, CAM_POST_Z1 - 12.0, M4_CLR)])
    # Hollow central cable chase + M6 locking cross-hole at Z = 154
    cam_post -= box_from_bounds(MAST_BACK + 8.0, -12.0, CAM_POST_Z0 - 1.0, MAST_FRONT - 8.0, 12.0, CAM_POST_Z1 - 12.0)
    cam_post -= Pos(MAST_X, 0.0, DECK_TOP_Z + 24.0) * Rot(90, 0, 0) * Cylinder(M6_CLR * 0.5, 44.0)
    cam_post = tag(cam_post, "PETG_Stage1_Camera_Post", COL_PETG)
    structural.append(cam_post)
    printable["PETG_Stage1_Camera_Post"] = cam_post

    # UNIVERSAL 2-PIECE SCREW-CLAMP PHONE CRADLE (Fits OnePlus Nord 73.3 mm + ANY 64..88 mm Android phone w/ case!)
    # Exact same 44 mm M4 bolt pattern -> moves straight onto Stage-2 Z-Carriage later!
    ph_x0 = MAST_FRONT + 7.0      # 92.0 mm (flush on Stage-1 Post front face!)
    ph_z_m4 = CAM_POST_Z1 - 12.0  # 348.0 mm (M4 hole center)
    ph_z_base = ph_z_m4 - 14.0    # 334.0 mm
    phone_base = box_from_bounds(ph_x0 + 24.5, -48.0, ph_z_base, ph_x0 + 28.5, 48.0, ph_z_base + 92.0)
    # Horizontal M4 thumbscrew adjustment slot (30 mm travel -> 64..88 mm phone width!) + screen access cutout
    phone_base -= box_from_bounds(ph_x0 + 23.0, -45.0, ph_z_base + 40.0, ph_x0 + 30.0, -15.0, ph_z_base + 45.0)
    phone_base -= box_from_bounds(ph_x0 + 23.0, -10.0, ph_z_base + 22.0, ph_x0 + 30.0,  28.0, ph_z_base + 76.0)
    # Twin bridge arms + rear 2x M4 flange
    phone_base += box_from_bounds(ph_x0 + 4.0,  18.0, ph_z_base + 8.0, ph_x0 + 24.5,  26.0, ph_z_base + 20.0)
    phone_base += box_from_bounds(ph_x0 + 4.0, -26.0, ph_z_base + 8.0, ph_x0 + 24.5, -18.0, ph_z_base + 20.0)
    phone_base += poly_yz([(-30.0, ph_z_m4 - 8.0), (30.0, ph_z_m4 - 8.0), (30.0, ph_z_m4 + 8.0), (-30.0, ph_z_m4 + 8.0)],
                          ph_x0, 4.0, [(-22.0, ph_z_m4, M4_CLR), (22.0, ph_z_m4, M4_CLR)])
    # Fixed Left Jaw (+Y = +44..+48, 16 mm deep for cased phones!) + twin bottom stops w/ 32 mm USB-C slot
    phone_base += box_from_bounds(ph_x0 + 28.5,  44.0, ph_z_base, ph_x0 + 44.5,  48.0, ph_z_base + 84.0)
    phone_base += box_from_bounds(ph_x0 + 28.5,  16.0, ph_z_base, ph_x0 + 44.5,  44.0, ph_z_base + 6.0)
    phone_base += box_from_bounds(ph_x0 + 28.5, -44.0, ph_z_base, ph_x0 + 44.5, -16.0, ph_z_base + 6.0)
    phone_base = tag(phone_base, "PLA_Phone_Clamp_Base", COL_PLA_OR)
    structural.append(phone_base)
    printable["PLA_Phone_Clamp_Base"] = phone_base

    # Sliding Right Jaw (positioned at Y = -34.5..-30.5 for OnePlus Nord 73.3 mm; slides to fit 64..88 mm!)
    phone_jaw = box_from_bounds(ph_x0 + 28.5, -44.0, ph_z_base + 32.0, ph_x0 + 31.5, -34.5, ph_z_base + 53.0)
    phone_jaw += box_from_bounds(ph_x0 + 28.5, -34.5, ph_z_base + 6.5, ph_x0 + 44.5, -30.5, ph_z_base + 84.0)
    phone_jaw -= Pos(ph_x0 + 30.0, -39.0, ph_z_base + 42.5) * Rot(0, 90, 0) * Cylinder(M4_CLR * 0.5, 10.0)
    phone_jaw = tag(phone_jaw, "PLA_Phone_Clamp_Jaw", COL_PETG)
    structural.append(phone_jaw)
    printable["PLA_Phone_Clamp_Jaw"] = phone_jaw

    hardware.append(tag(box_from_bounds(ph_x0 + 32.0, -30.0, ph_z_base + 6.5, ph_x0 + 32.0 + PHONE_T, -30.0 + PHONE_W, ph_z_base + 6.5 + PHONE_H), "OnePlus_Nord_SLAM_Cam", COL_BLUE))

    # -------------------------------------------------------------------------
    # C. 3x SELF-ALIGNING PETG MOTOR PODS + OMNI WHEELS / MOTORS
    # -------------------------------------------------------------------------
    for wname, deg in (("M1_FrontLeft", 60.0), ("M2_FrontRight", -60.0), ("M3_Rear", 180.0)):
        rad = math.radians(deg)
        ux, uy = math.cos(rad), math.sin(rad)
        tx, ty = -uy, ux
        pcx, pcy = ux * 165.0, uy * 165.0

        w_in  = (ux * (WHEEL_RING_R - 18.0), uy * (WHEEL_RING_R - 18.0), WHEEL_R)
        w_out = (ux * (WHEEL_RING_R + 18.0), uy * (WHEEL_RING_R + 18.0), WHEEL_R)
        # RMCS-3070: the 6 mm shaft is 7 mm off the Ø37 mm gearbox center.
        gb_z = WHEEL_R + 7.0
        hardware.append(tag(oriented_cyl(w_in, w_out, WHEEL_DIA), f"OmniWheel_100mm_{wname}", COL_WHEEL))
        # EasyMech hub: OD 59 mm, length 31 mm, 6 mm bore. Sits on the 30 mm shaft, just outboard of the screw heads.
        hardware.append(tag(oriented_cyl((ux * 169.0, uy * 169.0, WHEEL_R), (ux * 200.0, uy * 200.0, WHEEL_R), 59.0), f"Hub_6mm_{wname}", COL_AL))
        # RMCS-3070: 87 mm body without the shaft, gearbox face at radius 165 mm, Ø37 mm.
        hardware.append(tag(oriented_cyl((ux * 78.0, uy * 78.0, gb_z), (ux * 165.0, uy * 165.0, gb_z), 37.0), f"RMCS3070_{wname}", COL_STEEL))

        if wname in ("M1_FrontLeft", "M2_FrontRight"):
            sign = 1.0 if deg > 0 else -1.0
            y_lo, y_hi = min(sign * 100.0, sign * 172.0), max(sign * 100.0, sign * 172.0)
            pod_holes = [(XBAR_MBACK_X, sign * 118.0, M5_CLR), (XBAR_MBACK_X, sign * 150.0, M5_CLR),
                         (XBAR_MFRONT_X, sign * 118.0, M5_CLR), (XBAR_MFRONT_X, sign * 150.0, M5_CLR)]
            pod = box_xy_holes(25.0, y_lo, XBAR_Z0 - 8.0, 112.0, y_hi, XBAR_Z0, pod_holes)
            pod += poly_xz([(45.0, RAIL_Z0), (85.0, RAIL_Z0), (85.0, XBAR_Z0 - 8.0), (45.0, XBAR_Z0 - 8.0)], sign * 104.0, 8.0, [(55.0, 96.0, M5_CLR), (75.0, 96.0, M5_CLR)])
        else:
            pod_holes = [(XBAR_REAR_X, -45.0, M5_CLR), (XBAR_REAR_X, 45.0, M5_CLR)]
            pod = box_xy_holes(-225.0, -80.0, XBAR_Z0 - 8.0, -168.0, 80.0, XBAR_Z0, pod_holes)
            for cy in (-76.0, 76.0):
                pod += poly_xz([(-205.0, RAIL_Z0), (-168.0, RAIL_Z0), (-168.0, XBAR_Z0 - 8.0), (-205.0, XBAR_Z0 - 8.0)], cy, 8.0, [(-186.0, 96.0, M5_CLR)])
        for hx, hy, _ in pod_holes:
            hole_audit.append((f"PETG_MotorPod_{wname}", hx, hy))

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

        # RMCS-3070 face: 6x M3 on Ø31 mm PCD, 7 mm above the 6 mm shaft. Hub pocket is Ø62 x 33 mm.
        face_r = 165.0
        pod += oriented_cyl((ux * (face_r - 8.0), uy * (face_r - 8.0), gb_z),
                            (ux * (face_r + 4.0), uy * (face_r + 4.0), gb_z), 50.0)
        pod -= oriented_cyl((ux * (face_r - 10.0), uy * (face_r - 10.0), WHEEL_R),
                            (ux * (face_r + 40.0), uy * (face_r + 40.0), WHEEL_R), 8.0)
        pod -= oriented_cyl((ux * (face_r + 5.0), uy * (face_r + 5.0), WHEEL_R),
                            (ux * (face_r + 38.0), uy * (face_r + 38.0), WHEEL_R), 62.0)
        gb_a, gb_b = (ux * (face_r - 2.0), uy * (face_r - 2.0), gb_z), (ux * (face_r + 6.0), uy * (face_r + 6.0), gb_z)
        t_dir, z_dir = Vector(tx, ty, 0.0), Vector(0.0, 0.0, 1.0)
        for k in range(6):
            ang = math.radians(k * 60.0)
            off = t_dir * (15.5 * math.cos(ang)) + z_dir * (15.5 * math.sin(ang))
            pod -= oriented_cyl((gb_a[0] + off.X, gb_a[1] + off.Y, gb_a[2] + off.Z),
                                (gb_b[0] + off.X, gb_b[1] + off.Y, gb_b[2] + off.Z), M3_CLR)
        # Stay one solid after the hub pocket: a post inboard of the hub, then a bar above it.
        pod += oriented_cyl((ux * (face_r - 6.0), uy * (face_r - 6.0), gb_z),
                            (ux * (face_r - 6.0), uy * (face_r - 6.0), 108.0), 14.0)
        pod += oriented_cyl((ux * (face_r - 6.0), uy * (face_r - 6.0), 100.0),
                            (ux * (face_r + 24.0), uy * (face_r + 24.0), 100.0), 12.0)
        pod = tag(pod, f"PETG_MotorPod_{wname}", COL_PETG)
        structural.append(pod)
        if wname != "M2_FrontRight":
            printable[f"PETG_MotorPod_{wname}"] = pod

    # -------------------------------------------------------------------------
    # D. STAGE-2-READY REAR CORNERS, BATTERY TRAY & FRONT DECK
    # -------------------------------------------------------------------------
    for rname, sign in (("PETG_RearCorner_EStop_L", 1.0), ("PETG_RearCorner_Buck_R", -1.0)):
        y_in, y_out = min(sign * 100.0, sign * 182.0), max(sign * 100.0, sign * 182.0)
        rc_holes = [(XBAR_REAR_X, sign * 125.0, M5_CLR), (XBAR_REAR_X, sign * 150.0, M5_CLR)]
        for hx, hy, _ in rc_holes:
            hole_audit.append((rname, hx, hy))
        rc = box_xy_holes(-225.0, y_in, 104.0, -205.0, y_out, XBAR_Z0, rc_holes)
        rc += box_from_bounds(-205.0, y_in, 104.0, -110.0, y_out, 116.0)
        rc += poly_xz([(-205.0, RAIL_Z0), (-110.0, RAIL_Z0), (-110.0, 104.0), (-205.0, 104.0)], sign * 104.0, 8.0, [(-185.0, 97.0, M5_CLR), (-130.0, 97.0, M5_CLR)])
        cy_a, cy_b = min(sign * 160.0, sign * 176.0), max(sign * 160.0, sign * 176.0)
        by_a, by_b = min(sign * 136.0, sign * 176.0), max(sign * 136.0, sign * 176.0)
        rc += box_from_bounds(-225.0, cy_a, XBAR_Z0, -205.0, cy_b, 156.0)
        rc += box_from_bounds(-225.0, by_a, DECK_TOP_Z, -195.0, by_b, 156.0)
        if "EStop" in rname:
            # LA38-11ZS publishes a 22 mm panel cutout. The body hangs below the 12 mm shelf.
            rc -= Pos(-145.0, sign * 148.0, 110.0) * Cylinder(11.25, 24.0)
        rc = tag(rc, rname, COL_PETG)
        structural.append(rc)
        printable[rname] = rc

    # Widened Battery Tray: 101 x 156 mm inner cavity -> fits BOTH 151x98x95 SLA hard-case AND 4S2P 32650 shrink-wrap packs!
    bt_holes = [(-190.0, RAIL_Y, M5_CLR), (-115.0, RAIL_Y, M5_CLR), (-190.0, -RAIL_Y, M5_CLR), (-115.0, -RAIL_Y, M5_CLR)]
    for hx, hy, _ in bt_holes:
        hole_audit.append(("PETG_Battery_Ballast_Tray", hx, hy))
    batt_tray = box_xy_holes(-205.0, -100.0, XBAR_Z0, -98.5, 100.0, XBAR_Z0 + 6.0, bt_holes)
    for wx1, wy1, wx2, wy2 in ((-205.0, -81.0, -202.25, 81.0), (-101.25, -81.0, -98.5, 81.0),
                               (-205.0, -81.0, -98.5, -78.0),  (-205.0,  78.0, -98.5, 81.0)):
        batt_tray += box_from_bounds(wx1, wy1, XBAR_Z0 + 6.0, wx2, wy2, XBAR_Z0 + 34.0)
    # Velcro slots for the 145 x 75 x 115 mm pack. The 145 mm side runs along Y.
    batt_tray -= box_from_bounds(-176.0, -83.0, 124.0, -152.0, 83.0, 136.0)
    batt_tray = tag(batt_tray, "PETG_Battery_Ballast_Tray", COL_PETG)
    structural.append(batt_tray)
    printable["PETG_Battery_Ballast_Tray"] = batt_tray

    # Insulated Rear Charge Pad Block (bolted to XBar_Rear rear face; projects to X=-241 mm -> 9.5 mm PROUD of rear omni wheel!)
    cp_blk = box_from_bounds(-241.0, -80.0, XBAR_Z0, -225.0, 80.0, DECK_TOP_Z + 2.0)
    # Raised 4 mm center insulating fin + blind Ø8.4 x 3.5 mm pocket for the ordered 8x3 mm N52 magnet.
    cp_blk += box_from_bounds(-245.0, -14.0, XBAR_Z0, -241.0, 14.0, DECK_TOP_Z + 2.0)
    # Opens on the rear face (X=-245) and stops 3.5 mm in, so the 3 mm magnet sits 0.5 mm recessed.
    cp_blk -= Pos(-243.45, 0.0, 121.0) * Rot(0, 90, 0) * Cylinder(4.2, 3.9)
    # 2x M5 rear T-slot mounting holes (Y=+-70, Z=120) + 4x M3 copper plate terminal holes
    for hy in (-70.0, 70.0):
        cp_blk -= Pos(-233.0, hy, 120.0) * Rot(0, 90, 0) * Cylinder(M5_CLR * 0.5, 22.0)
    for hy in (-50.0, -29.0, 29.0, 50.0):
        cp_blk -= Pos(-233.0, hy, 121.0) * Rot(0, 90, 0) * Cylinder(M3_CLR * 0.5, 22.0)
    cp_blk = tag(cp_blk, "PETG_Robot_ChargePad_Block", COL_PETG)
    structural.append(cp_blk)
    printable["PETG_Robot_ChargePad_Block"] = cp_blk

    # NOTE: Stage-1 3-Wheel 120 deg Omni needs ZERO caster wheel (CG X=-35 mm is 142 mm behind front wheels X=+107.5 mm!).
    # Bottom T-slots at X=175..215 remain open so Stage-2 PETG_Front_AntiTip_Bridge can bolt on later if needed.

    fd_holes = [(120.0, RAIL_Y, M5_CLR), (200.0, RAIL_Y, M5_CLR), (120.0, -RAIL_Y, M5_CLR), (200.0, -RAIL_Y, M5_CLR)]
    for hx, hy, _ in fd_holes:
        hole_audit.append(("PLA_Front_Electronics_Deck", hx, hy))
    front_deck = box_xy_holes(107.0, -100.0, XBAR_Z0, 214.0, 100.0, XBAR_Z0 + 5.8, fd_holes)
    deck_z = XBAR_Z0 + 5.8
    # Three IBT-2 boards, each 50 x 50 mm, M3 holes on a 40 mm square.
    for bx, by in ((137.0, 57.0), (137.0, 0.0), (137.0, -57.0)):
        front_deck += box_from_bounds(bx - 27.0, by - 27.0, deck_z, bx + 27.0, by + 27.0, deck_z + 2.0)
        for dx in (-20.0, 20.0):
            for dy in (-20.0, 20.0):
                front_deck -= Pos(bx + dx, by + dy, deck_z + 1.0) * Cylinder(M3_CLR * 0.5, 8.0)
    # Robu ESP32-S3 DevKit WROOM-1 N16R8 is 55 x 28 mm and has no mounting holes. Edge cradle, USB toward +X.
    esp_x0, esp_y0 = 168.0, -14.0
    front_deck += box_from_bounds(esp_x0 - 2.5, esp_y0 - 2.5, deck_z, esp_x0 + 57.5, esp_y0 + 30.5, deck_z + 6.0)
    front_deck -= box_from_bounds(esp_x0, esp_y0, deck_z + 1.5, esp_x0 + 55.4, esp_y0 + 28.4, deck_z + 8.0)
    front_deck -= box_from_bounds(esp_x0 + 52.0, esp_y0 + 6.0, deck_z + 1.5, esp_x0 + 59.0, esp_y0 + 22.0, deck_z + 8.0)
    # GY-521 is 20.8 x 15.8 mm, two Ø3 holes 15.1 mm apart.
    imu_x, imu_y = 178.0, 48.0
    front_deck += box_from_bounds(imu_x - 12.0, imu_y - 10.0, deck_z, imu_x + 12.0, imu_y + 10.0, deck_z + 2.0)
    for dx in (-7.55, 7.55):
        front_deck -= Pos(imu_x + dx, imu_y, deck_z + 1.0) * Cylinder(M3_CLR * 0.5, 8.0)
    front_deck = tag(front_deck, "PLA_Front_Electronics_Deck", COL_PLA_OR)
    structural.append(front_deck)
    printable["PLA_Front_Electronics_Deck"] = front_deck

    fl_holes = [(-90.0, RAIL_Y, M5_CLR), (10.0, RAIL_Y, M5_CLR), (-90.0, -RAIL_Y, M5_CLR), (10.0, -RAIL_Y, M5_CLR)]
    for hx, hy, _ in fl_holes:
        hole_audit.append(("PLA_Center_Floor_Tile", hx, hy))
    floor_tile = tag(box_xy_holes(-101.0, -100.0, RAIL_Z0 - 4.0, 24.0, 100.0, RAIL_Z0, fl_holes + [(-65.0, 0.0, 24.0), (-15.0, 0.0, 24.0)]), "PLA_Center_Floor_Tile", COL_PLA)
    structural.append(floor_tile)
    printable["PLA_Center_Floor_Tile"] = floor_tile

    # -------------------------------------------------------------------------
    # D2. BASE OBSTACLE & CLIFF SAFETY SENSOR RING (INDIA-AVAILABLE BREAKOUTS!)
    #     - 1x Front HC-SR04P (3.3V glass-door ultrasonic @ 0 deg)
    #     - 2x Front-Corner VL53L0X (+-30 deg) + 2x Downward Cliff VL53L0X (-Z)
    #     - 2x Side Perimeter VL53L0X (+-90 deg for omni strafing)
    #     - Floating Front Safety Bumper Bar w/ 3x NC Microswitches -> GPIO 42!
    # -------------------------------------------------------------------------
    # 1) PLA_Front_Sensor_Bay (mounts flush at X = 215..242 mm + fused side rail ears X = 195..224!)
    sb = box_from_bounds(215.0, -108.0, RAIL_Z0 - 8.0, 242.0, 108.0, XBAR_Z0 + 2.0)
    for sign in (1.0, -1.0):
        sb += poly_xz([(195.0, RAIL_Z0), (222.0, RAIL_Z0), (222.0, XBAR_Z0), (195.0, XBAR_Z0)],
                      sign * 104.0, 8.0, [(205.0, 100.0, M5_CLR)])
    # ACEBOTT HC-SR04 board is 49 x 21.5 mm. Cans are the standard Ø16 pair on a 26 mm pitch.
    sb -= box_from_bounds(218.0, -25.0, 88.5, 234.0, 25.0, 111.5)
    for hy in (-13.0, 13.0):
        sb -= Pos(230.0, hy, 100.0) * Rot(0, 90, 0) * Cylinder(8.25, 30.0)
    # Cut 2x Front +-30 deg VL53L0X optical windows (GY-530 breakout)
    for sign in (1.0, -1.0):
        ang = math.radians(sign * 30.0)
        p0 = (224.0, sign * 56.0, 100.0)
        p1 = (224.0 + 26.0 * math.cos(ang), sign * 56.0 + 26.0 * math.sin(ang), 100.0)
        sb -= oriented_cyl(p0, p1, 10.0)
        # GY-VL53L0X board is 10.5 x 13.3 mm. Seat it in a recess behind the window.
        sb -= box_from_bounds(212.0, sign * 48.5, 93.0, 226.0, sign * 63.5, 107.0)
    # Cut 2x Downward Cliff VL53L0X optical ports (straight down -Z at X=229, Y=+-82!)
    for hy in (-82.0, 82.0):
        sb -= Pos(229.0, hy, 88.0) * Cylinder(5.5, 20.0)
    # Twin guide studs fused 1 mm into SensorBay & engaging PLA_Front_Bumper_Bar at X = 246.0 mm
    for hy in (-40.0, 40.0):
        sb += Pos(243.5, hy, 97.0) * Rot(0, 90, 0) * Cylinder(3.0, 5.0)
    sb = tag(sb, "PLA_Front_Sensor_Bay", COL_PLA_OR)
    structural.append(sb)
    printable["PLA_Front_Sensor_Bay"] = sb

    # 2) PLA_Front_Bumper_Bar (floating mechanical bumper — open windows clear HC-SR04P & +-30 deg VL53L0X!)
    bmp = box_from_bounds(246.0, -104.0, 86.0, 254.0, 104.0, 108.0)
    # Cans are Ø16 on a 26 mm pitch. Leave a center rib so the middle switch has a wall.
    for hy in (-13.0, 13.0):
        bmp -= Pos(250.0, hy, 100.0) * Rot(0, 90, 0) * Cylinder(9.0, 16.0)
    for sign in (1.0, -1.0):
        y_a, y_b = min(sign * 52.0, sign * 78.0), max(sign * 52.0, sign * 78.0)
        bmp -= box_from_bounds(244.0, y_a, 92.0, 256.0, y_b, 108.5)
    # SS-5GL body is 19.8 x 6.4 x 6.4 mm, lever 14.5 mm. Three pockets, lever slots open forward.
    for sy, sz0 in ((-90.0, 91.0), (0.0, 78.0), (90.0, 91.0)):
        bmp += box_from_bounds(246.0, sy - 12.0, sz0 - 4.0, 260.0, sy + 12.0, sz0 + 12.0)
        bmp -= box_from_bounds(248.0, sy - 10.2, sz0 - 1.0, 256.5, sy + 10.2, sz0 + 6.0)
        bmp -= box_from_bounds(252.0, sy - 2.0, sz0 + 3.0, 261.0, sy + 2.0, sz0 + 14.0)
    bmp = tag(bmp, "PLA_Front_Bumper_Bar", COL_RED)
    structural.append(bmp)
    printable["PLA_Front_Bumper_Bar"] = bmp

    # 3) 2x PLA_Side_ToF_Pod_L/R (bolted to Rail_L/R outer side @ X = -35, Y = +-100 for +-90 deg omni strafing!)
    for sside, sign in (("L", 1.0), ("R", -1.0)):
        ya, yb = min(sign * 100.0, sign * 114.0), max(sign * 100.0, sign * 114.0)
        spod = box_from_bounds(-52.0, ya, RAIL_Z0, -18.0, yb, XBAR_Z0)
        spod -= Pos(-35.0, sign * 107.0, 100.0) * Rot(90, 0, 0) * Cylinder(5.5, 18.0)
        # 10.5 x 13.3 mm board, seated on the rail side of the pod. The listing gives one 3 mm hole and no pitch.
        recess_a, recess_b = sign * 100.0, sign * 102.4
        spod -= box_from_bounds(-41.8, min(recess_a, recess_b), 94.2, -28.2, max(recess_a, recess_b), 105.8)
        spod -= Pos(-46.0, sign * 107.0, 100.0) * Rot(90, 0, 0) * Cylinder(M5_CLR * 0.5, 18.0)
        spod -= Pos(-24.0, sign * 107.0, 100.0) * Rot(90, 0, 0) * Cylinder(M5_CLR * 0.5, 18.0)
        spod = tag(spod, f"PLA_Side_ToF_Pod_{sside}", COL_PLA_OR)
        structural.append(spod)
        if sside == "L":
            printable["PLA_Side_ToF_Pod_L"] = spod

    # Sensor PCB Hardware Models (visual confirmation in 3D viewer)
    hardware.append(tag(box_from_bounds(218.0, -22.5, 90.0, 224.0, 22.5, 110.0), "HC_SR04P_FrontGlass_Ultrasonic", COL_BLUE))
    hardware.append(tag(box_from_bounds(168.0, 14.0, 116.0, 200.0, 36.0, 122.0), "TCA9548A_8Ch_I2C_Mux", COL_BLUE))
    for hy in (-82.0, 82.0):
        hardware.append(tag(box_from_bounds(223.5, hy - 12.5, 92.5, 234.5, hy + 12.5, 96.0), f"VL53L0X_Cliff_{'L' if hy>0 else 'R'}", COL_RED))
    for hy in (-112.0, 112.0):
        hardware.append(tag(box_from_bounds(-47.5, hy - 1.5, 94.5, -22.5, hy + 1.5, 105.5), f"VL53L0X_Side_{'L' if hy>0 else 'R'}", COL_RED))

    # -------------------------------------------------------------------------
    # E. STAGE-1 ELECTRONICS, BATTERY, IMU & ZERO-VOLT WALL DOCK
    # -------------------------------------------------------------------------
    # Battery sits directly on widened Battery Tray floor (151x98x95 SLA hard-case OR 4S2P 32650 shrink-wrap pack!)
    # Pro-Range pack is 145 x 75 x 115 mm. The 145 mm side runs along the tray.
    hardware.append(tag(box_from_bounds(-189.25, -72.5, 116.0, -114.25, 72.5, 231.0), "LiFePO4_12V8_18Ah_145x75x115", COL_GREEN))

    for bname, bx, by in (("BTS7960_M1", 137.0, 57.0), ("BTS7960_M2", 137.0, 0.0), ("BTS7960_M3", 137.0, -57.0)):
        hardware.append(tag(box_from_bounds(bx - 25.0, by - 25.0, 118.0, bx + 25.0, by + 25.0, 161.0), bname, COL_AL))
    hardware.append(tag(box_from_bounds(168.0, -14.0, 118.0, 223.0, 14.0, 132.0), "ESP32_S3_N16R8_55x28", COL_BLUE))
    hardware.append(tag(box_from_bounds(167.6, 40.1, 118.0, 188.4, 55.9, 122.0), "MPU6050_GY521", COL_GREEN))
    hardware.append(tag(box_from_bounds(156.0, -28.0, 116.0, 206.0, 28.0, 138.0), "Powered_USB3_Hub", COL_WHEEL))
    hardware.append(tag(Pos(-145.0, 148.0, 138.5) * Cylinder(18.0, 44.6), "EStop_Housing", COL_YELLOW))
    hardware.append(tag(Pos(-145.0, 148.0, 171.0) * Cylinder(22.0, 20.0), "Mushroom_EStop_Red", COL_RED))
    hardware.append(tag(box_from_bounds(-242.5,  22.0, 112.0, -241.0,  57.0, 130.0), "Robot_CopperPlate_Pos", COL_COPPER))
    hardware.append(tag(box_from_bounds(-242.5, -57.0, 112.0, -241.0, -22.0, 130.0), "Robot_CopperPlate_GND", COL_COPPER))
    # 8x3 mm N52, 0.5 mm behind the fin face at X=-245.
    hardware.append(tag(Pos(-243.0, 0.0, 121.0) * Rot(0, 90, 0) * Cylinder(4.0, 3.0), "Robot_DockInterlock_Magnet_N52_8x3", COL_STEEL))

    # Printable zero-volt wall dock. Front face is dock_x (toward the robot, +X).
    # +V dome tip rests 16 mm proud of that face. The GND dome is the same cartridge
    # with the bolt set 6 mm longer (first-mate / last-break). The SS-5GL lever tip
    # sits 4 mm behind the +V tip, so it clicks only after the springs have compressed 4 mm.
    dock_x = -345.0
    housing = box_from_bounds(dock_x - 40.0, -100.0, 24.0, dock_x, 100.0, 214.0)
    housing -= box_from_bounds(dock_x - 30.0, -62.0, 24.0, dock_x + 1.0, 62.0, 108.0)  # rear omni wheel arch
    for y in (39.5, -39.5):
        housing -= Pos(dock_x - 12.0, y, 121.0) * Rot(0, 90, 0) * Cylinder(8.2, 24.6)  # Ø16.4 cartridge socket
        for dy in (-12.2, 12.2):
            housing -= Pos(dock_x - 4.0, y + dy, 121.0) * Rot(0, 90, 0) * Cylinder(1.4, 12.0)  # M3 pilots
    housing -= box_from_bounds(dock_x - 16.0, -11.0, 112.0, dock_x - 2.0, 11.0, 130.0)  # SS-5GL body, 19.8 mm across
    housing -= box_from_bounds(dock_x - 2.0, -2.0, 116.0, dock_x + 14.0, 2.0, 126.0)  # 14.5 mm lever through the lip
    housing -= box_from_bounds(dock_x - 28.0, -16.0, 132.0, dock_x - 8.0, 16.0, 148.0)  # MC-38 reed slot
    for sign in (1.0, -1.0):
        for z in (118.0, 132.0):
            housing -= Pos(dock_x - 7.0, sign * 100.0, z) * Rot(90, 0, 0) * Cylinder(M4_CLR * 0.5, 18.0)
    for y, z in ((-80.0, 48.0), (80.0, 48.0), (-80.0, 200.0), (80.0, 200.0)):
        housing -= Pos(dock_x - 20.0, y, z) * Rot(0, 90, 0) * Cylinder(3.25, 46.0)  # wall screws
    for y in (-30.0, 30.0):
        housing -= Pos(dock_x - 4.0, y, 206.0) * Rot(0, 90, 0) * Cylinder(M4_CLR * 0.5, 12.0)  # ArUco card
    housing = tag(housing, "PLA_Dock_Housing", COL_PLA)
    dock_parts.append(housing)
    printable["PLA_Dock_Housing"] = housing

    def make_spring_plunger(y):
        face = dock_x
        part = Pos(face - 12.0, y, 121.0) * Rot(0, 90, 0) * Cylinder(8.0, 24.0)
        part += Pos(face + 2.0, y, 121.0) * Rot(0, 90, 0) * Cylinder(16.0, 4.0)
        part -= Pos(face - 10.0, y, 121.0) * Rot(0, 90, 0) * Cylinder(3.3, 44.0)
        part -= Pos(face - 6.0, y, 121.0) * Rot(0, 90, 0) * Cylinder(4.6, 20.0)  # Ø9.2 spring bore, 8x25 mm spring
        af = 10.6  # M6 nut across flats, 0.6 mm clearance
        r = (af / 2.0) / math.cos(math.pi / 6.0)
        hex_pts = [
            (y + r * math.cos(math.radians(60 * i + 30)),
             121.0 + r * math.sin(math.radians(60 * i + 30)))
            for i in range(6)
        ]
        with BuildPart() as hp:
            with BuildSketch(Plane.YZ.offset(face - 24.0)):
                Polygon(*hex_pts, align=None)
            extrude(amount=6.0)
        part -= hp.part
        for dy in (-12.2, 12.2):
            part -= Pos(face + 2.0, y + dy, 121.0) * Rot(0, 90, 0) * Cylinder(M3_CLR * 0.5, 8.0)
        return part

    plunger_pos = tag(make_spring_plunger(39.5), "PETG_Dock_SpringPlunger", COL_PETG)
    plunger_gnd = tag(make_spring_plunger(-39.5), "PETG_Dock_SpringPlunger_GND", COL_PETG)
    dock_parts.extend([plunger_pos, plunger_gnd])
    printable["PETG_Dock_SpringPlunger"] = plunger_pos

    def make_vfunnel(sign):
        x0, x1 = dock_x, dock_x + 70.0
        pts = [
            (x0, sign * 84.0),
            (x1, sign * 124.0),
            (x1, sign * 146.0),
            (x0, sign * 104.0),
        ]
        if sign < 0:
            pts.reverse()
        with BuildPart() as bp:
            with BuildSketch(Plane.XY.offset(100.0)):
                Polygon(*pts, align=None)
            extrude(amount=48.0)
        part = bp.part
        tab_y0, tab_y1 = sign * 100.2, sign * 120.0
        part += box_from_bounds(dock_x - 14.0, min(tab_y0, tab_y1), 108.0, dock_x, max(tab_y0, tab_y1), 142.0)
        for z in (118.0, 132.0):
            part -= Pos(dock_x - 7.0, sign * 110.0, z) * Rot(90, 0, 0) * Cylinder(M4_CLR * 0.5, 28.0)
        return part

    funnel_l = tag(make_vfunnel(1.0), "PLA_Dock_VFunnel_L", COL_PLA)
    funnel_r = tag(make_vfunnel(-1.0), "PLA_Dock_VFunnel_R", COL_PLA)
    dock_parts.extend([funnel_l, funnel_r])
    printable["PLA_Dock_VFunnel_L"] = funnel_l
    printable["PLA_Dock_VFunnel_R"] = funnel_r

    def _void_at(part, xyz, size=1.0):
        hit = part.intersect(Pos(*xyz) * Box(size, size, size))
        if hit is None:
            return 0.0
        if hasattr(hit, "volume"):
            return hit.volume
        return sum(solid.volume for solid in hit)

    assert len(housing.solids()) == 1, "dock housing split into multiple solids"
    assert len(plunger_pos.solids()) == 1, "spring plunger split into multiple solids"
    assert len(funnel_l.solids()) == 1 and len(funnel_r.solids()) == 1, "v-funnel split into multiple solids"
    assert plunger_pos.bounding_box().min.X < dock_x - 21.0 < plunger_pos.bounding_box().max.X
    assert _void_at(plunger_pos, (dock_x - 21.0, 39.5, 121.0)) < 1e-3, "M6 nut pocket did not open"
    assert _void_at(cp_blk, (-243.5, 0.0, 121.0), 0.8) < 1e-3, "magnet pocket did not open"
    assert _void_at(cp_blk, (-241.2, 0.0, 121.0), 0.3) > 1e-3, "magnet pocket broke through the fin"

    # Brass domes: +V tip at dock_x+16, GND tip at dock_x+22 (6 mm longer, same cartridge).
    hardware.append(tag(Pos(dock_x + 10.0, 39.5, 121.0) * Rot(0, 90, 0) * Cylinder(5.5, 12.0), "Dock_BrassDome_Pos", COL_COPPER))
    hardware.append(tag(Pos(dock_x + 13.0, -39.5, 121.0) * Rot(0, 90, 0) * Cylinder(5.5, 18.0), "Dock_BrassDome_GND_FirstMate", COL_COPPER))
    hardware.append(tag(box_from_bounds(dock_x - 15.0, -3.2, 114.0, dock_x - 5.0, 3.2, 124.0), "Dock_SS5GL_Body", COL_GREEN))
    hardware.append(tag(box_from_bounds(dock_x - 5.0, -1.0, 120.0, dock_x + 12.0, 1.0, 122.0), "Dock_SS5GL_Lever", COL_GREEN))
    hardware.append(tag(box_from_bounds(dock_x - 26.0, -14.0, 134.0, dock_x - 10.0, 14.0, 146.0), "Dock_MC38_Reed", COL_GREEN))
    hardware.append(tag(box_from_bounds(dock_x, -50.0, 220.0, dock_x + 2.0, 50.0, 320.0), "ArUco_100mm_DockTarget", COL_WHITE))

    # Stage-1 Simplified Wire Harness (No Mast Drag Chain Yet!)
    wires.extend(wire_conduit_boxes([(-165.0, 0.0, 210.0), (-145.0, 148.0, 120.0), (112.0, 90.0, 120.0), (136.0, 66.0, 126.0)], 5.5, COL_RED, "Wire14AWG_MainBus"))
    wires.extend(wire_conduit_boxes([(112.0, 66.0, 120.0), (112.0, -66.0, 120.0), (188.0, -66.0, 126.0)], 5.5, COL_RED, "Wire14AWG_MainR"))
    wires.extend(wire_conduit_boxes([(156.0, 0.0, 128.0), (65.0, 0.0, 170.0), (65.0, 0.0, 345.0), (120.0, 0.0, 345.0)], 4.5, COL_BLUE, "USBC_Phone_SLAM"))

    # -------------------------------------------------------------------------
    # F. AUTOMATED T-SLOT HOLE AUDIT + STAGE-1 STL & STEP EXPORTS
    # -------------------------------------------------------------------------
    slots_2020 = [
        ("Rail_L", "X",  RAIL_Y, RAIL_X_MIN, RAIL_X_MAX),
        ("Rail_R", "X", -RAIL_Y, RAIL_X_MIN, RAIL_X_MAX),
        ("XBar_Rear",     "Y", XBAR_REAR_X,   -XBAR_HALF_Y, XBAR_HALF_Y),
        ("XBar_MastBack", "Y", XBAR_MBACK_X,  -XBAR_HALF_Y, XBAR_HALF_Y),
        ("XBar_MastFront","Y", XBAR_MFRONT_X, -XBAR_HALF_Y, XBAR_HALF_Y),
    ]
    bad = [h for h in hole_audit if min((abs(h[1] - pos) if ax == "Y" and lo <= h[2] <= hi else abs(h[2] - pos) if ax == "X" and lo <= h[1] <= hi else 999.0) for _, ax, pos, lo, hi in slots_2020) > 0.01]
    print(f"=== STAGE-1 T-SLOT AUDIT: {len(hole_audit)} Holes | Misaligned: {len(bad)} ===")
    assert not bad, f"Bad holes: {bad}"

    STL_DIR.mkdir(parents=True, exist_ok=True)
    keep_stls = {f"{nm}.stl" for nm in printable}
    for old_stl in STL_DIR.glob("*.stl"):
        if old_stl.name not in keep_stls:
            old_stl.unlink()
    print(f"=== STAGE-1 PRINT-READY STLs ({len(printable)} Unique Parts <= 220x220 mm) ===")
    for nm, part in sorted(printable.items()):
        bb = part.bounding_box()
        dx, dy, dz = bb.max.X - bb.min.X, bb.max.Y - bb.min.Y, bb.max.Z - bb.min.Z
        dims = sorted([dx, dy, dz])
        assert dims[1] <= 220.0 and dims[2] <= 220.0, f"{nm} exceeds 220mm bed: {dims}"
        assert len(part.solids()) == 1, f"{nm} split into {len(part.solids())} solids"
        export_stl(part, str(STL_DIR / f"{nm}.stl"), tolerance=0.05, angular_tolerance=0.1)
        print(f"  [OK] {nm:30s} | {dx:5.1f} x {dy:5.1f} x {dz:5.1f} mm  (flat: {dims[1]:.0f}x{dims[2]:.0f})")

    struct_asm = Compound(label="Ramu_Stage1_Structure", children=structural)
    export_step(struct_asm, str(OUT_DIR / "ramu_stage1_structure.step"))
    print(f"Exported: {OUT_DIR / 'ramu_stage1_structure.step'} ({len(structural)} solids)")

    full_asm = Compound(label="Ramu_Stage1_Autonomous_Base", children=structural + hardware + wires + dock_parts)
    export_step(full_asm, str(OUT_DIR / "ramu_stage1_full.step"))
    print(f"Exported: {OUT_DIR / 'ramu_stage1_full.step'} ({len(structural + hardware + wires + dock_parts)} parts)")
    return struct_asm, full_asm


struct_asm, full_asm = build_stage1()
result = struct_asm
