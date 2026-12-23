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
    GeomType,
    Plane,
    Polygon,
    Pos,
    Rot,
    Vector,
    chamfer,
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

# Stage-1 Camera Post (219 mm tall <= 220 bed). Phone clamp bolts to the top; no laptop under it.
CAM_POST_Z0 = 141.0               # Engages 27 mm inside PETG_Mast_BaseSaddle sleeve (Z=130..168); 9.75 mm under M6 bolt
CAM_POST_Z1 = 360.0               # Total height = 219 mm (fits 220x220 bed!)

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


def _faces_of_edge(part, edge):
    found = []
    for face in part.faces():
        for face_edge in face.edges():
            if face_edge.wrapped.IsSame(edge.wrapped):
                found.append(face)
                break
    return found


def _hole_zones(part):
    zones = []
    for edge in part.edges():
        if edge.geom_type != GeomType.CIRCLE:
            continue
        bb = edge.bounding_box()
        radius = 0.5 * max(bb.max.X - bb.min.X, bb.max.Y - bb.min.Y, bb.max.Z - bb.min.Z)
        zones.append((bb.center(), radius))
    return zones


def _in_box(point, box, pad):
    x1, y1, z1, x2, y2, z2 = box
    return (x1 - pad) <= point.X <= (x2 + pad) and (y1 - pad) <= point.Y <= (y2 + pad) and (z1 - pad) <= point.Z <= (z2 + pad)


def _near_hole(edge, holes):
    samples = [edge.position_at(t) for t in (0.08, 0.5, 0.92)]
    for point in samples:
        for center, radius in holes:
            if (point - center).length < radius + 3.5:
                return True
    return False


def strength_chamfer(part, name, keepouts, length=1.2, min_area=45.0, min_len=8.0):
    """Add a 45° brace on inside corners. Outside edges and fit surfaces stay sharp."""
    holes = _hole_zones(part)
    boxes = keepouts.get(name, ())
    chosen = []
    for edge in part.edges():
        if edge.geom_type != GeomType.LINE or edge.length < min_len:
            continue
        if _near_hole(edge, holes):
            continue
        midpoint = edge.position_at(0.5)
        if any(_in_box(midpoint, box, 0.8) for box in boxes):
            continue
        faces = _faces_of_edge(part, edge)
        if len(faces) != 2:
            continue
        if faces[0].geom_type != GeomType.PLANE or faces[1].geom_type != GeomType.PLANE:
            continue
        areas = (faces[0].area, faces[1].area)
        if min(areas) < min_area:
            continue
        normal_a = faces[0].normal_at(midpoint)
        normal_b = faces[1].normal_at(midpoint)
        if abs(normal_a.dot(normal_b)) > 0.35:
            continue
        score = normal_a.cross(edge.tangent_at(0.5)).dot(normal_b)
        if score > -0.3:
            continue
        chosen.append(edge)
    if not chosen:
        return part, 0
    before = part.volume
    try:
        braced = chamfer(chosen, length)
    except ValueError:
        braced = part
        done = 0
        for _ in range(len(chosen)):
            pending = []
            for edge in braced.edges():
                if edge.geom_type != GeomType.LINE or edge.length < min_len:
                    continue
                if _near_hole(edge, _hole_zones(braced)):
                    continue
                midpoint = edge.position_at(0.5)
                if any(_in_box(midpoint, box, 0.8) for box in boxes):
                    continue
                faces = _faces_of_edge(braced, edge)
                if len(faces) != 2:
                    continue
                if faces[0].geom_type != GeomType.PLANE or faces[1].geom_type != GeomType.PLANE:
                    continue
                if min(faces[0].area, faces[1].area) < min_area:
                    continue
                normal_a = faces[0].normal_at(midpoint)
                normal_b = faces[1].normal_at(midpoint)
                if abs(normal_a.dot(normal_b)) > 0.35:
                    continue
                if normal_a.cross(edge.tangent_at(0.5)).dot(normal_b) > -0.3:
                    continue
                pending.append(edge)
            if not pending:
                break
            pending.sort(key=lambda item: item.length, reverse=True)
            applied = False
            for edge in pending:
                try:
                    braced = chamfer([edge], length)
                    done += 1
                    applied = True
                    break
                except ValueError:
                    continue
            if not applied:
                break
        if done == 0:
            return part, 0
        print(f"  [chamfer] {name}: {done} braces, one at a time")
        assert braced.volume + 1.0 >= before, f"{name} chamfer removed material"
        return braced, done
    print(f"  [chamfer] {name}: {len(chosen)} braces, +{braced.volume - before:.0f} mm³")
    assert braced.volume + 1.0 >= before, f"{name} chamfer removed material"
    return braced, len(chosen)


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
    phone_jaw = box_from_bounds(ph_x0 + 28.5, -46.0, ph_z_base + 32.0, ph_x0 + 31.5, -34.5, ph_z_base + 53.0)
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
        # EasyMech hub: OD 59 mm, length 31 mm, 6 mm bore. Sits on the 30 mm shaft (r=172..203), 1 mm clear of the 6 mm pod faceplate (r=165..171).
        hardware.append(tag(oriented_cyl((ux * 172.0, uy * 172.0, WHEEL_R), (ux * 203.0, uy * 203.0, WHEEL_R), 59.0), f"Hub_6mm_{wname}", COL_AL))
        # RMCS-3070: 87 mm body without the shaft, gearbox face at radius 165 mm, Ø37 mm.
        hardware.append(tag(oriented_cyl((ux * 78.0, uy * 78.0, gb_z), (ux * 165.0, uy * 165.0, gb_z), 37.0), f"RMCS3070_{wname}", COL_STEEL))

        if wname in ("M1_FrontLeft", "M2_FrontRight"):
            sign = 1.0 if deg > 0 else -1.0
            y_lo, y_hi = min(sign * 100.0, sign * 172.0), max(sign * 100.0, sign * 172.0)
            pod_holes = [(XBAR_MBACK_X, sign * 118.0, M5_CLR), (XBAR_MBACK_X, sign * 150.0, M5_CLR),
                         (XBAR_MFRONT_X, sign * 118.0, M5_CLR), (XBAR_MFRONT_X, sign * 150.0, M5_CLR)]
            pod = box_xy_holes(25.0, y_lo, XBAR_Z0 - 8.0, 112.0, y_hi, XBAR_Z0, pod_holes)
            pod += poly_xz([(45.0, RAIL_Z0), (85.0, RAIL_Z0), (85.0, XBAR_Z0), (45.0, XBAR_Z0)], sign * 104.0, 8.0, [(55.0, 100.0, M5_CLR), (75.0, 100.0, M5_CLR)])
            # Ø10.5 mm bolt-head relief on the outer side of the 8 mm ear so M5 Allen heads clear the Z=102 top flange
            for hx in (55.0, 75.0):
                pod -= Pos(hx, sign * 116.0, 100.0) * Rot(90, 0, 0) * Cylinder(5.25, 16.0)
        else:
            pod_holes = [(XBAR_REAR_X, -45.0, M5_CLR), (XBAR_REAR_X, 45.0, M5_CLR)]
            pod = box_xy_holes(-225.0, -80.0, XBAR_Z0 - 8.0, -152.0, 80.0, XBAR_Z0, pod_holes)
            for cy in (-76.0, 76.0):
                pod += poly_xz([(-205.0, RAIL_Z0), (-152.0, RAIL_Z0), (-152.0, XBAR_Z0), (-205.0, XBAR_Z0)], cy, 8.0, [(-186.0, 100.0, M5_CLR)])
                # Ø10.5 mm bolt-head relief on the inner side of the 8 mm ear so M5 Allen heads clear the Z=102 top flange
                pod -= Pos(-186.0, (64.0 if cy > 0 else -64.0), 100.0) * Rot(90, 0, 0) * Cylinder(5.25, 16.0)
        for hx, hy, _ in pod_holes:
            hole_audit.append((f"PETG_MotorPod_{wname}", hx, hy))

        # 6 mm thick motor faceplate at r = 165..171 (flush against RMCS-3070 gearbox face at r=165, 1 mm clear of EasyMech hub at r=172).
        face_r = 165.0
        fp_pts = [(ux * r + tx * dt, uy * r + ty * dt) for r, dt in ((face_r, -28.0), (face_r + 6.0, -28.0), (face_r + 6.0, 28.0), (face_r, 28.0))]
        with BuildPart() as bp_fp:
            with BuildSketch(Plane.XY.offset(30.0)):
                Polygon(*fp_pts, align=None)
            extrude(amount=XBAR_Z0 - 8.0 - 30.0)
        pod += bp_fp.part
        # Twin 6 mm side gussets at |t| = 22..28 (clear of Ø37 motor body at |t| <= 18.5) + top bridge above motor (Z = 78..102).
        rib_r0 = 142.0 if wname in ("M1_FrontLeft", "M2_FrontRight") else 152.0
        for side_t in (-25.0, 25.0):
            rib_pts = [(ux * r + tx * dt, uy * r + ty * dt) for r, dt in ((rib_r0, side_t - 3.0), (face_r + 2.0, side_t - 3.0), (face_r + 2.0, side_t + 3.0), (rib_r0, side_t + 3.0))]
            with BuildPart() as bp_r:
                with BuildSketch(Plane.XY.offset(42.0)):
                    Polygon(*rib_pts, align=None)
                extrude(amount=XBAR_Z0 - 8.0 - 42.0)
            pod += bp_r.part
        top_pts = [(ux * r + tx * dt, uy * r + ty * dt) for r, dt in ((rib_r0, -28.0), (face_r + 6.0, -28.0), (face_r + 6.0, 28.0), (rib_r0, 28.0))]
        with BuildPart() as bp_top:
            with BuildSketch(Plane.XY.offset(78.0)):
                Polygon(*top_pts, align=None)
            extrude(amount=XBAR_Z0 - 8.0 - 78.0)
        pod += bp_top.part

        # RMCS-3070 face: Ø13 shaft/pilot bore at WHEEL_R=50, 6x M3 on Ø31 mm PCD around gb_z=57 with Ø6.4x3.2 counterbores so M3x6/M3x8 heads sit flush inside r=171.
        pod -= oriented_cyl((ux * (face_r - 2.0), uy * (face_r - 2.0), WHEEL_R),
                            (ux * (face_r + 8.0), uy * (face_r + 8.0), WHEEL_R), 13.0)
        gb_a, gb_b = (ux * (face_r - 2.0), uy * (face_r - 2.0), gb_z), (ux * (face_r + 8.0), uy * (face_r + 8.0), gb_z)
        cb_a, cb_b = (ux * (face_r + 2.8), uy * (face_r + 2.8), gb_z), (ux * (face_r + 8.0), uy * (face_r + 8.0), gb_z)
        t_dir, z_dir = Vector(tx, ty, 0.0), Vector(0.0, 0.0, 1.0)
        for k in range(6):
            ang = math.radians(k * 60.0)
            off = t_dir * (15.5 * math.cos(ang)) + z_dir * (15.5 * math.sin(ang))
            pod -= oriented_cyl((gb_a[0] + off.X, gb_a[1] + off.Y, gb_a[2] + off.Z),
                                (gb_b[0] + off.X, gb_b[1] + off.Y, gb_b[2] + off.Z), M3_CLR)
            pod -= oriented_cyl((cb_a[0] + off.X, cb_a[1] + off.Y, cb_a[2] + off.Z),
                                (cb_b[0] + off.X, cb_b[1] + off.Y, cb_b[2] + off.Z), 6.4)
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
        rc += poly_xz([(-205.0, RAIL_Z0), (-110.0, RAIL_Z0), (-110.0, XBAR_Z0), (-205.0, XBAR_Z0)], sign * 104.0, 8.0, [(-185.0, 100.0, M5_CLR), (-130.0, 100.0, M5_CLR)])
        for hx in (-185.0, -130.0):
            rc -= Pos(hx, sign * 116.0, 100.0) * Rot(90, 0, 0) * Cylinder(5.25, 16.0)
        cy_a, cy_b = min(sign * 160.0, sign * 176.0), max(sign * 160.0, sign * 176.0)
        by_a, by_b = min(sign * 136.0, sign * 176.0), max(sign * 136.0, sign * 176.0)
        rc += box_from_bounds(-225.0, cy_a, XBAR_Z0, -205.0, cy_b, 156.0)
        rc += box_from_bounds(-225.0, by_a, DECK_TOP_Z, -195.0, by_b, 156.0)
        if "EStop" in rname:
            # LA38-11ZS publishes a 22 mm panel cutout for 1-6 mm panels; counterbore underside 7.5 mm (leaving 4.5 mm top lip) so stock lock nut threads on cleanly.
            rc -= Pos(-145.0, sign * 148.0, 110.0) * Cylinder(11.25, 24.0)
            rc -= Pos(-145.0, sign * 148.0, 107.75) * Cylinder(18.0, 7.6)
        rc = tag(rc, rname, COL_PETG)
        structural.append(rc)
        printable[rname] = rc

    # Widened Battery Tray: 101 x 156 mm inner cavity -> fits BOTH 151x98x95 SLA hard-case AND 4S2P 32650 shrink-wrap packs!
    bt_holes = [(-190.0, RAIL_Y, M5_CLR), (-115.0, RAIL_Y, M5_CLR), (-190.0, -RAIL_Y, M5_CLR), (-115.0, -RAIL_Y, M5_CLR)]
    for hx, hy, _ in bt_holes:
        hole_audit.append(("PETG_Battery_Ballast_Tray", hx, hy))
    batt_tray = box_xy_holes(-205.0, -100.0, XBAR_Z0, -98.5, 100.0, XBAR_Z0 + 6.0, bt_holes)
    for wx1, wy1, wx2, wy2 in ((-205.0, -81.5, -201.0, 81.5), (-102.5, -81.5, -98.5, 81.5),
                               (-205.0, -81.5, -98.5, -77.0), (-205.0,  77.0, -98.5, 81.5)):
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
    # 2x M5 rear T-slot mounting holes (Y=+-70, Z=120) w/ 3 mm counterbore so M5x20 gets 7 mm engagement + flush heads
    for hy in (-70.0, 70.0):
        cp_blk -= Pos(-233.0, hy, 120.0) * Rot(0, 90, 0) * Cylinder(M5_CLR * 0.5, 22.0)
        cp_blk -= Pos(-239.5, hy, 120.0) * Rot(0, 90, 0) * Cylinder(4.8, 3.4)
    # Two isolated top-opening terminal pockets (X=-236..-228, 8 mm deep) for M3 nuts + M3 ring lugs + 2.5 sq.mm wires!
    # Leaves a 5 mm front wall behind each copper plate and a 3 mm solid insulating back wall (X=-228..-225) shielding the 2020 aluminum bar.
    for sign in (1.0, -1.0):
        ya, yb = min(sign * 23.0, sign * 56.0), max(sign * 23.0, sign * 56.0)
        cp_blk -= box_from_bounds(-236.0, ya, 115.0, -228.0, yb, DECK_TOP_Z + 3.0)
    # 4x M3 copper plate terminal holes (only through the 5 mm front wall into the insulated pockets!)
    for hy in (-50.0, -29.0, 29.0, 50.0):
        cp_blk -= Pos(-238.5, hy, 121.0) * Rot(0, 90, 0) * Cylinder(M3_CLR * 0.5, 8.0)
    cp_blk = tag(cp_blk, "PETG_Robot_ChargePad_Block", COL_PETG)
    structural.append(cp_blk)
    printable["PETG_Robot_ChargePad_Block"] = cp_blk

    # NOTE: Stage-1 3-Wheel 120 deg Omni needs ZERO caster wheel (CG X=-35 mm is 142 mm behind front wheels X=+107.5 mm!).
    # Bottom T-slots at X=175..215 remain open so Stage-2 PETG_Front_AntiTip_Bridge can bolt on later if needed.

    fd_holes = [(120.0, RAIL_Y, M5_CLR), (200.0, RAIL_Y, M5_CLR), (120.0, -RAIL_Y, M5_CLR), (200.0, -RAIL_Y, M5_CLR)]
    for hx, hy, _ in fd_holes:
        hole_audit.append(("PLA_Front_Electronics_Deck", hx, hy))
    front_deck = box_xy_holes(107.0, -100.0, XBAR_Z0, 214.0, 100.0, XBAR_Z0 + 6.0, fd_holes)
    # Left outer open-air IMU ear (X=160..192, Y=+100..+119.5 -> total Y=-100..+119.5 = 219.5 mm, clear of Front_Sensor_Bay at X=195 and M1 pod at X<=105)
    front_deck += box_from_bounds(160.0,  100.0, XBAR_Z0, 192.0,  119.5, XBAR_Z0 + 6.0)
    deck_z = XBAR_Z0 + 6.0

    def cut_m3_thru_with_nut(part, hx, hy, z_bot, z_top):
        part -= Pos(hx, hy, 0.5 * (z_bot + z_top)) * Cylinder(M3_CLR * 0.5, (z_top - z_bot) + 2.0)
        # Underside M3 hex nut pocket (5.8 mm across flats -> circumradius 3.35 mm, 2.6 mm deep)
        hex_pts = [(3.35 * math.cos(i * math.pi / 3.0), 3.35 * math.sin(i * math.pi / 3.0)) for i in range(6)]
        with BuildPart() as hex_cut:
            with BuildSketch(Plane.XY.offset(z_bot - 0.2)):
                Polygon(*hex_pts)
            extrude(amount=2.8)
        part -= Pos(hx, hy, 0.0) * hex_cut.part
        return part

    # 1) Rear row: Three BTS7960 (IBT-2) boards (50 x 50 mm, M3 holes on 40 x 40 mm square)
    #    All 12 M3 holes at Y=+-77..+-37 are inside the open gap between 2020 rails (Y=+-80) -> full through-holes + underside M3 nut pockets!
    for bx, by in ((134.0, 57.0), (134.0, 0.0), (134.0, -57.0)):
        front_deck += box_from_bounds(bx - 26.0, by - 26.0, deck_z, bx + 26.0, by + 26.0, deck_z + 2.0)
        # 30 x 30 mm heatsink airflow window directly under the aluminum fins (leaves 5 mm solid border to M3 holes)
        front_deck -= Pos(bx, by, XBAR_Z0 + 4.0) * Box(30.0, 30.0, 12.0)
        for dx in (-20.0, 20.0):
            for dy in (-20.0, 20.0):
                front_deck = cut_m3_thru_with_nut(front_deck, bx + dx, by + dy, XBAR_Z0, deck_z + 2.0)
    # Zip-tie strap slots flanking each BTS7960 along X=134 (all inside Y=+-80 open gap, clear of rails!)
    for zy in (-77.5, -28.5, 28.5, 77.5):
        front_deck -= Pos(134.0, zy, XBAR_Z0 + 4.0) * Box(6.0, 3.2, 12.0)

    # 2) Front row: Two 50 x 70 mm Perfboard bays side-by-side (Perfboard #1: ESP32-S3, Perfboard #2: 3.3V/GND rails + Mux/Shifter)
    #    50 mm along X (163..213), 70 mm along Y (-74..-4 and +4..+74). All 8 holes inside open gap (-80..+80) -> full through-holes!
    #    3.0 mm raised corner standoffs keep underside solder joints completely clear of the deck.
    for py_c in (-39.0, 39.0):
        px_c = 188.0
        for dx in (-22.0, 22.0):
            for dy in (-32.0, 32.0):
                front_deck += Pos(px_c + dx, py_c + dy, deck_z + 1.5) * Cylinder(4.2, 3.0)
                # Slotted M3 through-hole along Y (+-1.8 mm tolerance for 61..67 mm perfboard hole pitch)
                for sy in (-1.5, 0.0, 1.5):
                    front_deck -= Pos(px_c + dx, py_c + dy + sy, 0.5 * (XBAR_Z0 + deck_z + 3.0)) * Cylinder(M3_CLR * 0.5, 11.0)
                front_deck -= Pos(px_c + dx, py_c + dy, 0.5 * (XBAR_Z0 + deck_z + 3.0)) * Box(M3_CLR, 3.0, 11.0)
                # Underside recessed nut channel (6.0 mm wide x 9.0 mm long x 2.6 mm deep)
                front_deck -= Pos(px_c + dx, py_c + dy, XBAR_Z0 + 1.2) * Box(6.0, 9.0, 2.8)
    # Center wire & zip-tie slot between the two perfboards + outer zip-tie slots (Y=+-76.5, clear of Y=+-80 rails)
    front_deck -= Pos(188.0, 0.0, XBAR_Z0 + 3.0) * Box(42.0, 5.0, 8.0)
    for zy in (-76.5, 76.5):
        for zx in (172.0, 204.0):
            front_deck -= Pos(zx, zy, XBAR_Z0 + 3.0) * Box(5.0, 3.2, 8.0)

    # 3) Left outer ear (+Y): GY-521 (MPU-6050 IMU, 20.8 x 15.8 mm, 2x M3 15.1 mm apart) -> full through-holes + underside M3 nut pockets!
    imu_x, imu_y = 176.0, 110.5
    front_deck += box_from_bounds(imu_x - 12.0, imu_y - 8.5, deck_z, imu_x + 12.0, imu_y + 8.5, deck_z + 2.0)
    for dx in (-7.55, 7.55):
        front_deck = cut_m3_thru_with_nut(front_deck, imu_x + dx, imu_y, XBAR_Z0, deck_z + 2.0)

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
    # 1) PLA_Front_Sensor_Bay (mounts flush at X = 215..242 mm + fused side rail ears X = 195..222!)
    sb = box_from_bounds(215.0, -108.0, RAIL_Z0 - 8.0, 242.0, 108.0, XBAR_Z0 + 6.0)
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
    # Cut 2x Downward Cliff VL53L0X optical ports (straight down -Z at X=229, Y=+-82) + drop-in board pockets!
    for hy in (-82.0, 82.0):
        sb -= Pos(229.0, hy, 88.0) * Cylinder(5.5, 20.0)
        sb -= box_from_bounds(222.5, hy - 7.5, 92.0, 235.5, hy + 7.5, XBAR_Z0 + 7.0)
    # Twin guide studs fused 1 mm into SensorBay & engaging PLA_Front_Bumper_Bar at X = 246.0 mm
    for hy in (-40.0, 40.0):
        sb += Pos(243.5, hy, 97.0) * Rot(0, 90, 0) * Cylinder(3.0, 5.0)
    sb = tag(sb, "PLA_Front_Sensor_Bay", COL_PLA_OR)
    structural.append(sb)
    printable["PLA_Front_Sensor_Bay"] = sb

    # 2) PLA_Front_Bumper_Bar (floating mechanical bumper — enclosed top bridge Z=109..113 above HC-SR04P & +-30 deg VL53L0X windows!)
    bmp = box_from_bounds(246.0, -104.0, 85.0, 254.0, 104.0, 113.0)
    # Cans are Ø16 on a 26 mm pitch. Leave a center rib so the middle switch has a wall, plus 4 mm solid top bridge.
    for hy in (-13.0, 13.0):
        bmp -= Pos(250.0, hy, 100.0) * Rot(0, 90, 0) * Cylinder(9.0, 16.0)
    for sign in (1.0, -1.0):
        y_a, y_b = min(sign * 52.0, sign * 78.0), max(sign * 52.0, sign * 78.0)
        bmp -= box_from_bounds(244.0, y_a, 93.0, 256.0, y_b, 107.0)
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
        spod = box_from_bounds(-56.0, ya, RAIL_Z0, -14.0, yb, XBAR_Z0)
        spod -= Pos(-35.0, sign * 107.0, 100.0) * Rot(90, 0, 0) * Cylinder(5.5, 18.0)
        # 10.5 x 13.3 mm board seated on the rail side of the pod, plus bottom wire-exit slot so Dupont leads clear the 2020 rail.
        recess_a, recess_b = sign * 100.0, sign * 102.4
        spod -= box_from_bounds(-41.8, min(recess_a, recess_b), 94.2, -28.2, max(recess_a, recess_b), 105.8)
        spod -= box_from_bounds(-39.0, min(recess_a, recess_b), RAIL_Z0 - 1.0, -31.0, max(recess_a, recess_b), 95.0)
        spod -= Pos(-46.0, sign * 107.0, 100.0) * Rot(90, 0, 0) * Cylinder(M5_CLR * 0.5, 18.0)
        spod -= Pos(-24.0, sign * 107.0, 100.0) * Rot(90, 0, 0) * Cylinder(M5_CLR * 0.5, 18.0)
        spod = tag(spod, f"PLA_Side_ToF_Pod_{sside}", COL_PLA_OR)
        structural.append(spod)
        if sside == "L":
            printable["PLA_Side_ToF_Pod_L"] = spod

    # Sensor PCB Hardware Models (visual confirmation in 3D viewer)
    hardware.append(tag(box_from_bounds(218.0, -22.5, 90.0, 224.0, 22.5, 110.0), "HC_SR04P_FrontGlass_Ultrasonic", COL_BLUE))
    hardware.append(tag(box_from_bounds(172.0, -62.0, 116.0, 204.0, -40.0, 122.0), "TCA9548A_8Ch_I2C_Mux", COL_BLUE))
    for hy in (-82.0, 82.0):
        hardware.append(tag(box_from_bounds(223.75, hy - 6.65, 92.5, 234.25, hy + 6.65, 96.0), f"VL53L0X_Cliff_{'L' if hy>0 else 'R'}", COL_RED))
    for sign in (-1.0, 1.0):
        ya, yb = min(sign * 100.2, sign * 102.2), max(sign * 100.2, sign * 102.2)
        hardware.append(tag(box_from_bounds(-41.5, ya, 94.5, -28.5, yb, 105.5), f"VL53L0X_Side_{'L' if sign>0 else 'R'}", COL_RED))

    # -------------------------------------------------------------------------
    # E. STAGE-1 ELECTRONICS, BATTERY, IMU & ZERO-VOLT WALL DOCK
    # -------------------------------------------------------------------------
    # Battery sits directly on widened Battery Tray floor (151x98x95 SLA hard-case OR 4S2P 32650 shrink-wrap pack!)
    # Pro-Range pack is 145 x 75 x 115 mm. The 145 mm side runs along the tray.
    hardware.append(tag(box_from_bounds(-189.25, -72.5, 116.0, -114.25, 72.5, 231.0), "LiFePO4_12V8_18Ah_145x75x115", COL_GREEN))

    for bname, bx, by in (("BTS7960_M1", 137.0, 57.0), ("BTS7960_M2", 137.0, 0.0), ("BTS7960_M3", 137.0, -57.0)):
        hardware.append(tag(box_from_bounds(bx - 25.0, by - 25.0, 118.0, bx + 25.0, by + 25.0, 161.0), bname, COL_AL))
    hardware.append(tag(box_from_bounds(172.0, -27.5, 118.0, 200.0, 27.5, 132.0), "ESP32_S3_N16R8_55x28", COL_BLUE))
    hardware.append(tag(box_from_bounds(167.6, 40.1, 118.0, 188.4, 55.9, 122.0), "MPU6050_GY521", COL_GREEN))
    hardware.append(tag(Pos(-145.0, 148.0, 138.5) * Cylinder(18.0, 44.6), "EStop_Housing", COL_YELLOW))
    hardware.append(tag(Pos(-145.0, 148.0, 171.0) * Cylinder(22.0, 20.0), "Mushroom_EStop_Red", COL_RED))
    hardware.append(tag(box_from_bounds(-242.5,  22.0, 112.0, -241.0,  57.0, 130.0), "Robot_CopperPlate_Pos", COL_COPPER))
    hardware.append(tag(box_from_bounds(-242.5, -57.0, 112.0, -241.0, -22.0, 130.0), "Robot_CopperPlate_GND", COL_COPPER))
    # 8x3 mm N52, 0.5 mm behind the fin face at X=-245.
    hardware.append(tag(Pos(-243.0, 0.0, 121.0) * Rot(0, 90, 0) * Cylinder(4.0, 3.0), "Robot_DockInterlock_Magnet_N52_8x3", COL_STEEL))

    # Printable zero-volt wall dock (2-piece flush tower: front PLA_Dock_Housing + rear PLA_Dock_RearBay).
    # Front face is dock_x (toward the robot, +X). Total stacked depth = 120 mm (200 x 190 mm flush silhouette).
    # +V dome tip rests 16 mm proud of dock_x; GND dome is 6 mm longer (first-mate / last-break).
    # The SS-5GL lever tip sits 4 mm behind the +V tip, clicking only after springs compress 4 mm.
    dock_x = -345.0
    housing = box_from_bounds(dock_x - 40.0, -100.0, 24.0, dock_x, 100.0, 214.0)
    housing -= box_from_bounds(dock_x - 30.0, -62.0, 24.0, dock_x + 1.0, 62.0, 108.0)  # rear omni wheel arch (10 mm solid back wall shields charger)
    for y in (39.5, -39.5):
        housing -= Pos(dock_x - 12.0, y, 121.0) * Rot(0, 90, 0) * Cylinder(8.2, 24.6)  # Ø16.4 cartridge socket
        for dy in (-12.2, 12.2):
            # M3 clearance hole (Ø3.4) through 6 mm front wall into a rear-accessible M3 nut pocket -> fits M3x12 + M3 hex nut (zero plastic threads!)
            housing -= Pos(dock_x - 4.0, y + dy, 121.0) * Rot(0, 90, 0) * Cylinder(M3_CLR * 0.5, 16.0)
            housing -= box_from_bounds(dock_x - 25.0, y + dy - 3.3, 117.7, dock_x - 6.0, y + dy + 3.3, 124.3)
    housing -= box_from_bounds(dock_x - 16.0, -11.0, 112.0, dock_x - 2.0, 11.0, 130.0)  # SS-5GL body, 19.8 mm across
    housing -= box_from_bounds(dock_x - 2.0, -2.0, 116.0, dock_x + 14.0, 2.0, 126.0)  # 14.5 mm lever through the lip
    housing -= box_from_bounds(dock_x - 28.0, -16.0, 132.0, dock_x - 8.0, 16.0, 148.0)  # MC-38 reed slot
    # Rear wire & plunger-tail pass-through cavity opening into PLA_Dock_RearBay (zero exposed wires!)
    housing -= box_from_bounds(dock_x - 41.0, -56.0, 112.0, dock_x - 24.0, 56.0, 150.0)
    # V-funnel M4 clearance holes + rear-accessible trapped M4 hex nut pockets (fits M4x16 through 8 mm funnel tab + 4.5 mm wall + M4 nut!)
    for sign in (1.0, -1.0):
        nut_ya, nut_yb = min(sign * 91.5, sign * 95.5), max(sign * 91.5, sign * 95.5)
        for z in (118.0, 132.0):
            housing -= Pos(dock_x - 7.0, sign * 96.0, z) * Rot(90, 0, 0) * Cylinder(M4_CLR * 0.5, 14.0)
            housing -= box_from_bounds(dock_x - 41.0, nut_ya, z - 4.0, dock_x - 3.0, nut_yb, z + 4.0)
    # 4x M5 front-to-rear-bay mounting bolts (10 mm flange at back + Ø10.4 counterbore from front -> fits M5x20!)
    for y, z in ((-82.0, 44.0), (82.0, 44.0), (-82.0, 196.0), (82.0, 196.0)):
        housing -= Pos(dock_x - 20.0, y, z) * Rot(0, 90, 0) * Cylinder(M5_CLR * 0.5, 46.0)
        housing -= Pos(dock_x - 15.0, y, z) * Rot(0, 90, 0) * Cylinder(5.2, 31.0)
    # Top-loading 45° dovetail slide slot on the upper front face (Z = 152..214 mm) for swappable PLA_Dock_ArUco_Tile.
    # 45° bevel prints 100% support-free when PLA_Dock_Housing lies back-face down on the bed!
    slot_pts = [
        (dock_x + 0.5, -30.3),
        (dock_x - 3.0, -33.8),
        (dock_x - 3.0,  33.8),
        (dock_x + 0.5,  30.3),
    ]
    with BuildPart() as bp_slot:
        with BuildSketch(Plane.XY.offset(152.0)):
            Polygon(*slot_pts, align=None)
        extrude(amount=62.5)
    housing -= bp_slot.part
    housing = tag(housing, "PLA_Dock_Housing", COL_PLA)
    dock_parts.append(housing)
    printable["PLA_Dock_Housing"] = housing

    # Swappable slide-in multicolor ArUco tile (OpenCV DICT_4X4_50, ID 0, exact bytes {181, 50}).
    # Slides down from top (Z=214) into the 45° dovetail slot with 0.35 mm sliding clearance; front white face is flush at dock_x.
    # Print flat on Bambu P1S (0.2 mm layers): 0.0..2.8 mm White PLA, 1 filament swap at 2.8 mm -> Black PLA (0.4 mm raised cells).
    aruco_bits_4x4 = (
        (1, 0, 1, 1),
        (0, 1, 0, 1),
        (0, 0, 1, 1),
        (0, 0, 1, 0),
    )
    tile_pts = [
        (dock_x,       -29.95),
        (dock_x - 2.8, -32.75),
        (dock_x - 2.8,  32.75),
        (dock_x,        29.95),
    ]
    with BuildPart() as bp_tile:
        with BuildSketch(Plane.XY.offset(152.2)):
            Polygon(*tile_pts, align=None)
        extrude(amount=61.6)
    aruco_tile = bp_tile.part
    aruco_cell = 7.5  # 6x6 black-bordered marker = 45x45 mm centered inside the 60x60 mm white quiet zone
    aruco_y0 = -4.0 * aruco_cell
    aruco_z_top = 183.0 + 4.0 * aruco_cell  # 213.0 mm
    for gr in range(1, 7):
        for gc in range(1, 7):
            is_border = gr in (1, 6) or gc in (1, 6)
            is_black = is_border or (aruco_bits_4x4[gr - 2][gc - 2] == 0)
            if is_black:
                cy0 = aruco_y0 + gc * aruco_cell
                cz1 = aruco_z_top - gr * aruco_cell
                aruco_tile += box_from_bounds(dock_x - 0.05, cy0, cz1 - aruco_cell, dock_x + 0.4, cy0 + aruco_cell, cz1)
    aruco_tile = tag(aruco_tile, "PLA_Dock_ArUco_Tile", COL_WHITE)
    dock_parts.append(aruco_tile)
    printable["PLA_Dock_ArUco_Tile"] = aruco_tile

    def make_spring_plunger(y):
        face = dock_x
        part = Pos(face - 12.0, y, 121.0) * Rot(0, 90, 0) * Cylinder(8.0, 24.0)
        part += Pos(face + 2.0, y, 121.0) * Rot(0, 90, 0) * Cylinder(18.0, 4.0)
        part -= Pos(face - 10.0, y, 121.0) * Rot(0, 90, 0) * Cylinder(3.3, 44.0)  # Ø6.6 sliding bore for M6 bolt
        part -= Pos(face - 6.0, y, 121.0) * Rot(0, 90, 0) * Cylinder(4.6, 20.0)   # Ø9.2 spring bore, 8x25 mm spring
        # Flat rear face at X=face-24 lets 2x jam-nutted M6 nuts + M6 ring crimp lug slide freely back into the dock cavity!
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
        tab_y0, tab_y1 = sign * 100.2, sign * 108.2
        part += box_from_bounds(dock_x - 14.0, min(tab_y0, tab_y1), 108.0, dock_x, max(tab_y0, tab_y1), 142.0)
        for z in (118.0, 132.0):
            part -= Pos(dock_x - 7.0, sign * 104.2, z) * Rot(90, 0, 0) * Cylinder(M4_CLR * 0.5, 20.0)
        return part

    funnel_l = tag(make_vfunnel(1.0), "PLA_Dock_VFunnel_L", COL_PLA)
    funnel_r = tag(make_vfunnel(-1.0), "PLA_Dock_VFunnel_R", COL_PLA)
    dock_parts.extend([funnel_l, funnel_r])
    printable["PLA_Dock_VFunnel_L"] = funnel_l
    printable["PLA_Dock_VFunnel_R"] = funnel_r

    # Flush Rear Charger & Relay Bay (PLA_Dock_RearBay) — stacks directly behind PLA_Dock_Housing!
    # Outer envelope: 80 x 200 x 190 mm (X = -465..-385, Y = -100..+100, Z = 24..214) -> fits 220x220 bed!
    # Lower bay (Z=30..132, 152 x 102 x 74 mm) holds the 145x96x70 mm LiFePO4 charger horizontally with dual-side vents.
    # Upper bay (Z=137..208, 176 x 71 x 74 mm) holds the 12V 30A relay + L7812CV + all internal dock wiring.
    bay_x0 = dock_x - 120.0  # -465.0 (wall face)
    bay_x1 = dock_x - 40.0   # -385.0 (mates flush with PLA_Dock_Housing back face)
    rear_bay = box_from_bounds(bay_x0, -100.0, 24.0, bay_x1, 100.0, 214.0)
    # Lower charger bay cavity (6 mm back wall, 6 mm floor, 8 mm side walls -> 184 mm wide, 74 mm deep, 102 mm tall)
    rear_bay -= box_from_bounds(bay_x0 + 6.0, -76.0, 30.0, bay_x1 + 1.0, 76.0, 132.0)
    # Upper relay & wiring bay cavity (Z = 137..208, 5 mm divider shelf at Z = 132..137)
    rear_bay -= box_from_bounds(bay_x0 + 6.0, -88.0, 137.0, bay_x1 + 1.0, 88.0, 208.0)
    # Internal cable pass-through notch in the divider shelf so charger DC output rises cleanly into relay bay
    rear_bay -= box_from_bounds(bay_x0 + 8.0, -24.0, 131.0, bay_x0 + 26.0, 24.0, 138.0)
    # Dual-side cooling vent slots (left & right walls) aligned with charger brick ends + AC cord exit notches both sides
    for sign in (1.0, -1.0):
        ya, yb = min(sign * 74.0, sign * 101.0), max(sign * 74.0, sign * 101.0)
        for vz in (48.0, 72.0, 96.0, 116.0):
            rear_bay -= box_from_bounds(bay_x0 + 16.0, ya, vz - 6.0, bay_x1 - 14.0, yb, vz + 6.0)
        # AC cord exit notch at bottom-rear corner on BOTH sides (no mirroring needed!)
        rear_bay -= box_from_bounds(bay_x0 + 6.0, ya, 30.0, bay_x0 + 24.0, yb, 46.0)
    # 4x M6 wall-mounting screw holes on back wall (accessible from open front before bolting housing on!)
    for y, z in ((-60.0, 56.0), (60.0, 56.0), (-68.0, 186.0), (68.0, 186.0)):
        rear_bay -= Pos(bay_x0 + 3.0, y, z) * Rot(0, 90, 0) * Cylinder(3.25, 14.0)
    # 4x corner mounting bosses at front face (X = bay_x1-10..bay_x1) with M5 holes + trapped M5 nut pockets
    for sy, sz in ((-82.0, 44.0), (82.0, 44.0), (-82.0, 196.0), (82.0, 196.0)):
        by0, by1 = (-92.0, -72.0) if sy < 0 else (72.0, 92.0)
        bz0, bz1 = (30.0, 58.0) if sz < 100 else (184.0, 208.0)
        rear_bay += box_from_bounds(bay_x1 - 14.0, by0, bz0, bay_x1, by1, bz1)
        rear_bay -= Pos(bay_x1 - 7.0, sy, sz) * Rot(0, 90, 0) * Cylinder(M5_CLR * 0.5, 18.0)
        # M5 nut pocket (8.4 mm across flats) behind the 10 mm flange
        rear_bay -= box_from_bounds(bay_x1 - 15.0, sy - 4.4, sz - 4.4, bay_x1 - 9.5, sy + 4.4, sz + 4.4)
    rear_bay = tag(rear_bay, "PLA_Dock_RearBay", COL_PLA)
    dock_parts.append(rear_bay)
    printable["PLA_Dock_RearBay"] = rear_bay
    # 145 x 96 x 70 mm charger brick centered horizontally in lower bay; 12V 30A relay in upper bay
    hardware.append(tag(
        box_from_bounds(bay_x0 + 8.0, -72.5, 30.5, bay_x0 + 78.0, 72.5, 126.5),
        "Dock_LiFePO4_Charger_145x96x70", COL_AL_BLK,
    ))
    hardware.append(tag(
        box_from_bounds(bay_x0 + 10.0, -25.0, 137.5, bay_x0 + 50.0, 25.0, 161.5),
        "Dock_Relay_12V30A", COL_BLUE,
    ))

    def _void_at(part, xyz, size=1.0):
        hit = part.intersect(Pos(*xyz) * Box(size, size, size))
        if hit is None:
            return 0.0
        if hasattr(hit, "volume"):
            return hit.volume
        return sum(solid.volume for solid in hit)

    assert len(housing.solids()) == 1, "dock housing split into multiple solids"
    assert len(aruco_tile.solids()) == 1, "aruco tile split into multiple solids"
    assert len(plunger_pos.solids()) == 1, "spring plunger split into multiple solids"
    assert len(funnel_l.solids()) == 1 and len(funnel_r.solids()) == 1, "v-funnel split into multiple solids"
    assert len(rear_bay.solids()) == 1, "rear dock bay split into multiple solids"
    tile_hit = housing.intersect(aruco_tile)
    tile_overlap = 0.0 if tile_hit is None else (tile_hit.volume if hasattr(tile_hit, "volume") else sum(s.volume for s in tile_hit))
    assert tile_overlap < 1e-3, f"aruco tile intersects dock housing ({tile_overlap:.2f} mm3)"
    assert plunger_pos.bounding_box().min.X < dock_x - 21.0 < plunger_pos.bounding_box().max.X
    assert _void_at(plunger_pos, (dock_x - 21.0, 39.5, 121.0)) < 1e-3, "M6 sliding bore did not open"
    assert _void_at(cp_blk, (-232.0, 39.5, 121.0), 2.0) < 1e-3, "chargepad wire pocket did not open"
    assert _void_at(cp_blk, (-226.5, 39.5, 121.0), 0.5) > 1e-3, "chargepad back insulating wall missing"
    assert _void_at(cp_blk, (-243.5, 0.0, 121.0), 0.8) < 1e-3, "magnet pocket did not open"
    assert _void_at(cp_blk, (-241.2, 0.0, 121.0), 0.3) > 1e-3, "magnet pocket broke through the fin"
    assert _void_at(rear_bay, (bay_x0 + 40.0, 0.0, 80.0), 4.0) < 1e-3, "charger cavity did not open"
    assert _void_at(rear_bay, (bay_x0 + 40.0, 0.0, 170.0), 4.0) < 1e-3, "relay cavity did not open"
    for other in (housing, funnel_l, funnel_r):
        hit = rear_bay.intersect(other)
        overlap = 0.0 if hit is None else (hit.volume if hasattr(hit, "volume") else sum(s.volume for s in hit))
        assert overlap < 1.0, f"rear dock bay intersects {other.label}"

    # Brass domes: +V tip at dock_x+16, GND tip at dock_x+22 (6 mm longer, same cartridge).
    hardware.append(tag(Pos(dock_x + 10.0, 39.5, 121.0) * Rot(0, 90, 0) * Cylinder(5.5, 12.0), "Dock_BrassDome_Pos", COL_COPPER))
    hardware.append(tag(Pos(dock_x + 13.0, -39.5, 121.0) * Rot(0, 90, 0) * Cylinder(5.5, 18.0), "Dock_BrassDome_GND_FirstMate", COL_COPPER))
    hardware.append(tag(box_from_bounds(dock_x - 15.0, -3.2, 114.0, dock_x - 5.0, 3.2, 124.0), "Dock_SS5GL_Body", COL_GREEN))
    hardware.append(tag(box_from_bounds(dock_x - 5.0, -1.0, 120.0, dock_x + 12.0, 1.0, 122.0), "Dock_SS5GL_Lever", COL_GREEN))
    hardware.append(tag(box_from_bounds(dock_x - 26.0, -14.0, 134.0, dock_x - 10.0, 14.0, 146.0), "Dock_MC38_Reed", COL_GREEN))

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
    # Inside-corner braces. Fit pockets, bores, the wheel arch, and all 5 2020 extrusion seats
    # are kept out so a brace never closes a hole, sliding fit, or 2020 bar mating corner.
    bars_2020_keepouts = [
        (RAIL_X_MIN, 80.0, RAIL_Z0, RAIL_X_MAX, 100.0, XBAR_Z0),
        (RAIL_X_MIN, -100.0, RAIL_Z0, RAIL_X_MAX, -80.0, XBAR_Z0),
        (XBAR_REAR_X - 10.0, -XBAR_HALF_Y, XBAR_Z0, XBAR_REAR_X + 10.0, XBAR_HALF_Y, DECK_TOP_Z),
        (XBAR_MBACK_X - 10.0, -XBAR_HALF_Y, XBAR_Z0, XBAR_MBACK_X + 10.0, XBAR_HALF_Y, DECK_TOP_Z),
        (XBAR_MFRONT_X - 10.0, -XBAR_HALF_Y, XBAR_Z0, XBAR_MFRONT_X + 10.0, XBAR_HALF_Y, DECK_TOP_Z),
    ]
    strength_keepouts = {
        "PLA_Dock_Housing": [
            (-386.0, -66.0, 20.0, -343.0, 66.0, 112.0),
            (-363.0, -14.0, 108.0, -329.0, 14.0, 134.0),
            (-375.0, -18.0, 128.0, -351.0, 18.0, 152.0),
            (-386.0, -58.0, 110.0, -366.0, 58.0, 152.0),
            (-350.0, -36.0, 150.0, -343.0, 36.0, 216.0),
        ],
        "PLA_Dock_ArUco_Tile": [
            (-350.0, -36.0, 150.0, -343.0, 36.0, 216.0),
        ],
        "PLA_Dock_RearBay": [
            (-466.0, -96.0, 28.0, -384.0, 96.0, 210.0),
        ],
        "PETG_Mast_BaseSaddle": [(44.0, -22.0, 88.0, 86.0, 22.0, 172.0)] + bars_2020_keepouts,
        "PETG_Stage1_Camera_Post": [(44.0, -22.0, 139.0, 86.0, 22.0, 176.0)],
        "PETG_RearCorner_EStop_L": bars_2020_keepouts,
        "PETG_RearCorner_Buck_R": bars_2020_keepouts,
        "PETG_MotorPod_M1_FrontLeft": bars_2020_keepouts,
        "PETG_MotorPod_M2_FrontRight": bars_2020_keepouts,
        "PETG_MotorPod_M3_Rear": bars_2020_keepouts,
        "PLA_Front_Electronics_Deck": [
            (168.0, -32.0, 115.5, 205.0, 32.0, 126.0),
            (166.0, 38.0, 115.0, 192.0, 58.0, 122.0),
        ],
        "PLA_Front_Sensor_Bay": [
            (212.0, -28.0, 86.0, 240.0, 28.0, 116.0),
            (210.0, -66.0, 90.0, 228.0, -46.0, 110.0),
            (210.0, 46.0, 90.0, 228.0, 66.0, 110.0),
        ] + bars_2020_keepouts,
        "PLA_Front_Bumper_Bar": [
            (247.5, -101.0, 89.0, 257.5, -79.0, 98.0),
            (247.5, -11.0, 76.0, 257.5, 11.0, 85.0),
            (247.5, 79.0, 89.0, 257.5, 101.0, 98.0),
        ],
        "PLA_Phone_Clamp_Base": [
            (118.0, 42.0, 330.0, 142.0, 45.5, 422.0),
            (119.0, -46.0, 334.0, 142.0, -28.0, 422.0),
        ],
        "PLA_Phone_Clamp_Jaw": [(119.0, -32.2, 338.0, 140.0, -29.8, 420.0)],
        "PLA_Side_ToF_Pod_L": [(-48.0, 99.0, 89.0, -22.0, 115.0, 108.0)],
        "PLA_Side_ToF_Pod_R": [(-48.0, -115.0, 89.0, -22.0, -99.0, 108.0)],
        "PETG_Robot_ChargePad_Block": [
            (-247.0, -6.0, 115.0, -240.5, 6.0, 128.0),
            (-237.0, 22.0, 114.0, -227.0, 57.0, 134.0),
            (-237.0, -57.0, 114.0, -227.0, -22.0, 134.0),
        ],
        "PETG_Battery_Ballast_Tray": [(-178.0, -85.0, 122.0, -150.0, 85.0, 138.0)],
        "PLA_Dock_VFunnel_L": [(-343.0, 80.0, 96.0, -270.0, 152.0, 154.0)],
        "PLA_Dock_VFunnel_R": [(-343.0, -152.0, 96.0, -270.0, -80.0, 154.0)],
    }
    brace_labels = set(printable) | {
        "PETG_MotorPod_M2_FrontRight",
        "PLA_Side_ToF_Pod_R",
        "PETG_Dock_SpringPlunger_GND",
    }
    print("=== STAGE-1 INSIDE-CORNER BRACES ===")
    braced = {}
    for seq in (structural, dock_parts):
        for index, part in enumerate(seq):
            label = part.label or ""
            if label not in brace_labels:
                continue
            if label in braced:
                seq[index] = braced[label]
                continue
            before_bb = part.bounding_box()
            updated, _count = strength_chamfer(part, label, strength_keepouts)
            updated = tag(updated, label, part.color)
            after_bb = updated.bounding_box()
            grew = max(
                abs(after_bb.min.X - before_bb.min.X), abs(after_bb.max.X - before_bb.max.X),
                abs(after_bb.min.Y - before_bb.min.Y), abs(after_bb.max.Y - before_bb.max.Y),
                abs(after_bb.min.Z - before_bb.min.Z), abs(after_bb.max.Z - before_bb.max.Z),
            )
            assert grew < 0.4, f"{label} brace grew the outside by {grew:.2f} mm"
            assert len(updated.solids()) == 1, f"{label} split while bracing"
            braced[label] = updated
            seq[index] = updated
            if label in printable and printable[label] is part:
                printable[label] = updated
    assert _void_at(printable["PLA_Dock_Housing"], (dock_x - 10.0, 0.0, 60.0), 4.0) < 1e-3, "wheel arch closed"
    assert _void_at(printable["PLA_Dock_Housing"], (dock_x - 10.0, 0.0, 120.0), 1.5) < 1e-3, "switch pocket closed"
    assert _void_at(printable["PLA_Dock_RearBay"], (dock_x - 80.0, 0.0, 80.0), 4.0) < 1e-3, "charger bay closed"
    assert _void_at(printable["PLA_Dock_RearBay"], (dock_x - 80.0, 0.0, 170.0), 4.0) < 1e-3, "relay bay closed"
    assert _void_at(printable["PETG_Robot_ChargePad_Block"], (-243.5, 0.0, 121.0), 0.8) < 1e-3
    assert _void_at(printable["PETG_Dock_SpringPlunger"], (dock_x - 21.0, 39.5, 121.0)) < 1e-3
    assert _void_at(printable["PLA_Front_Electronics_Deck"], (186.0, 0.0, 120.0), 4.0) < 1e-3, "ESP cradle closed"
    assert _void_at(printable["PLA_Front_Bumper_Bar"], (252.0, -90.0, 93.0), 1.5) < 1e-3, "bumper switch pocket closed"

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
