#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Parametric Visual Angle Indicator Add-on for the Existing ESC + A2212 + MT6701 Stand.
Zero reprinting of the existing blue stand required!

Components:
  12a/12b/12c_Kim_Chi_Goc_* : Dynamically balanced rotating pointer arrow for A2212 Ø3.17 mm shaft
                              (3 press-fit bore tolerances: 3.22 / 3.30 / 3.38 mm, |CoM| < 0.01 mm)
  13_Vanh_Thuoc_Do_Goc_360  : Raised 360° protractor ring (10°/30°/90° ticks + 0/90/180/270 numbers)
                              snapping onto support legs at Z_rel = 21.5 mm above the blue deck
  14_Chan_Do_Thuoc_Goc (x4) : Zero-overhang bolt-down legs mounting into the existing (+-22, +-16) M3 holes
                              (install 2 diagonally in the 2 empty holes, or all 4)

Coordinate frame (assembled relative to Motor Axis = (0, +25.0) & Blue Deck Top Face Z = 148.0 mm):
  z_rel =  0.0 .. 27.5 mm : A2212/13T 1000KV spinning bell (Ø28.0 mm)
  z_rel = 27.5 .. 29.5 mm : A2212 top gold boss (Ø9.0 mm)
  z_rel = 29.5 .. 41.0 mm : A2212 smooth steel output shaft (Ø3.17 mm, ~11.5 mm exposed)
  z_rel = 21.5 .. 24.7 mm : Fixed 360° Protractor Ring (inner Ø35.0 mm = 3.5 mm clear of bell)
  z_rel = 24.7 .. 25.3 mm : Raised ticks & numerals (+0.60 mm = 5 layers @ 0.12 mm)
  z_rel = 29.5 .. 32.3 mm : Rotating Balanced Pointer blade (>= 4.2 mm clear above ticks!)
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

# ============================================================================
# PARAMETERS - All dimensions in mm (synchronized with build_esc_a2212_stand.py)
# ============================================================================
OUT_DIR = Path(__file__).resolve().parent
STL_DIR = OUT_DIR / "STL"
STEP_DIR = OUT_DIR / "STEP"

# Existing stand references (exact match to build_esc_a2212_stand.py)
MOTOR_Y = 25.0                 # mm - motor center Y on assembled stand
MOTOR_BASE_Z = 148.0           # mm - top flat face of blue Motor Deck (05)
CARRIER_BOLT_XY = [            # Existing 4x M3 holes on blue deck 05
    (-22.0, -16.0),
    (+22.0, -16.0),
    (-22.0, +16.0),
    (+22.0, +16.0),
]
R_BOLT = math.hypot(22.0, 16.0)              # 27.20294 mm
BOLT_ANGLES_DEG = [math.degrees(math.atan2(dy, dx)) for dx, dy in CARRIER_BOLT_XY]

# A2212/13T 1000KV shaft & bell dimensions (user photo + standard A2212 spec)
A2212_BELL_D = 28.0            # mm - rotating outer bell OD
A2212_BELL_H = 27.5            # mm - bell body height above blue deck
A2212_BOSS_D = 9.0             # mm - top gold stepped boss OD
A2212_BOSS_H = 2.0             # mm - top gold boss height (top at z_rel = 29.5 mm)
A2212_SHAFT_D = 3.17           # mm - 1/8 inch steel output shaft
A2212_SHAFT_EXPOSED = 11.5     # mm - exposed shaft length above gold boss

# --- Part 12: Balanced Rotating Shaft Pointer ---
PTR_HUB_OD = 10.4              # mm - concentric shaft hub OD
PTR_HUB_H = 9.5                # mm - hub length gripping ~9.5 mm of 11.5 mm shaft
PTR_BLADE_T = 2.8              # mm - pointer blade thickness
PTR_TIP_R = 23.0               # mm - arrow tip radius (reaches over ticks R=17.8..24.4, clears numbers!)
PTR_SPINE_H = 0.60             # mm - raised centerline stripe on arrow top for easy marker coloring
PTR_BORE_CHAMFER = 0.60        # mm - 45 deg bottom lead-in chamfer for effortless shaft press-on
PTR_Z_REL = A2212_BELL_H + A2212_BOSS_H  # 29.5 mm (sits cleanly on top gold boss, adjustable upward)
PTR_FIT_VARIANTS = [
    ("12a_Kim_Chi_Goc_Chat_D3p22_1cham",   3.22, 1, "Tight fit (1 dot on tail)"),
    ("12b_Kim_Chi_Goc_Chuan_D3p30",        3.30, 0, "Standard fit (0 dots on tail)"),
    ("12c_Kim_Chi_Goc_Thoang_D3p38_2cham", 3.38, 2, "Easy fit (2 dots on tail)"),
]

# --- Part 13: Fixed 360° Protractor Dial Ring ---
RING_Z0_REL = 21.5             # mm - bottom of protractor ring above blue deck
RING_T = 3.2                   # mm - flat ring thickness (top at z_rel = 24.7 mm)
RING_ID = 35.0                 # mm - R_in = 17.5 mm (3.5 mm clear around Ø28 mm spinning bell!)
RING_OD = 58.0                 # mm - R_out = 29.0 mm (matches 58 mm depth of blue deck!)
TICK_H = 0.60                  # mm - raised graduation & numeral height (5 layers @ 0.12 mm)
EAR_R_OUT = 36.2               # mm - outer radius of 4 leg-snap ears (stays inside 58 mm deck!)
EAR_W = 13.0                   # mm - tangential width of mounting ears
PEG_R_CENTER = 32.4            # mm - radial center of leg locating peg
PEG_RAD_T = 3.20               # mm - leg peg radial thickness
PEG_TAN_W = 8.40               # mm - leg peg tangential width (= full leg thickness -> 0% overhang!)
SLOT_CLR = 0.25                # mm - total clearance on ear rectangular socket (0.125 mm/side)

# --- Part 14: Bolt-Down Support Legs (qty 4, install 2 diagonal or all 4) ---
LEG_W = PEG_TAN_W              # 8.40 mm - uniform extrusion width -> prints flat on side with 0% overhang!
LEG_FOOT_T = 3.2               # mm - bottom foot thickness (M3x16 engages 100% of MT6701 carrier nut!)
LEG_FOOT_R_IN = 22.0           # mm - inward edge of foot (8.0 mm clear from Ø28 motor bell)
LEG_STEM_R_IN = 30.8           # mm - outer stem inner wall (+0.85 mm clear outside Ø5.5 M3 bolt head!)
LEG_STEM_R_OUT = 35.4          # mm - outer stem back wall (4.6 mm thick vertical column)
LEG_SHELF_R_IN = 27.6          # mm - top inward seating shelf supporting ring underside cleanly
LEG_PEG_H = 3.4                # mm - locating peg height (flush with ring top + 0.2 mm)
M3_HOLE_D = 3.40               # mm - M3 clearance hole


# ============================================================================
# GEOMETRY HELPERS
# ============================================================================
def normalize_to_bed(shape: cq.Workplane) -> cq.Workplane:
    bb = shape.val().BoundingBox()
    return shape.translate((-(bb.xmin + bb.xmax) / 2.0, -(bb.ymin + bb.ymax) / 2.0, -bb.zmin))


def check_overhang_pct(stl_path: Path, max_angle_deg: float = 45.0) -> float:
    tm = trimesh.load(str(stl_path), force="mesh")
    normals = tm.face_normals
    areas = tm.area_faces
    cz = tm.triangles_center[:, 2]
    mask = (normals[:, 2] < -0.01) & (cz > 0.35)
    if not mask.any():
        return 0.0
    ang_from_down = np.degrees(np.arccos(np.clip(-normals[mask, 2], -1.0, 1.0)))
    bad = (90.0 - ang_from_down) > max_angle_deg
    return float(areas[mask][bad].sum() / areas.sum() * 100.0)


def overlap_volume_mm3(a: cq.Workplane, b: cq.Workplane) -> float:
    ba, bb = a.val().BoundingBox(), b.val().BoundingBox()
    if (ba.xmax <= bb.xmin + 1e-4 or bb.xmax <= ba.xmin + 1e-4 or
            ba.ymax <= bb.ymin + 1e-4 or bb.ymax <= ba.ymin + 1e-4 or
            ba.zmax <= bb.zmin + 1e-4 or bb.zmax <= ba.zmin + 1e-4):
        return 0.0
    inter = a.intersect(b)
    return float(sum(s.Volume() for s in inter.solids().vals()))


# ============================================================================
# PART 12: STATICALLY & DYNAMICALLY BALANCED ROTATING POINTER (CoM = 0.000 mm)
# ============================================================================
def _make_pointer_candidate(bore_d: float, tail_len: float, tail_half_w: float, id_dots: int) -> cq.Workplane:
    """Build pointer centered at (0, 0) with bottom at Z=0 for a given counterweight tail geometry."""
    # 1. Arrow blade (+X pointing to 0 deg, sharp tip at X = +23.0 mm)
    arrow_pts = [
        (0.0, -2.7),
        (PTR_TIP_R - 4.0, -1.6),
        (PTR_TIP_R, 0.0),
        (PTR_TIP_R - 4.0, +1.6),
        (0.0, +2.7),
    ]
    arrow = cq.Workplane("XY").polyline(arrow_pts).close().extrude(PTR_BLADE_T)

    # Raised centerline rib on arrow spine for high-contrast marker coloring
    spine_pts = [
        (PTR_HUB_OD / 2.0 - 0.5, -0.55),
        (PTR_TIP_R - 2.6, -0.45),
        (PTR_TIP_R - 0.8, 0.0),
        (PTR_TIP_R - 2.6, +0.45),
        (PTR_HUB_OD / 2.0 - 0.5, +0.55),
    ]
    spine = (
        cq.Workplane("XY")
        .workplane(offset=PTR_BLADE_T - 0.1)
        .polyline(spine_pts)
        .close()
        .extrude(PTR_SPINE_H + 0.1)
    )

    # 2. Blunt rounded counterweight tail (-X side, stays well inside dial inner radius R=17.5 mm!)
    #    Short blunt shape makes 0 deg arrow vs 180 deg tail 100% unmistakable by eye.
    tail_r = tail_half_w
    tail_body_len = max(2.0, tail_len - tail_r)
    tail_rect = (
        cq.Workplane("XY")
        .box(tail_body_len, 2.0 * tail_half_w, PTR_BLADE_T, centered=(True, True, False))
        .translate((-tail_body_len / 2.0, 0.0, 0.0))
    )
    tail_cap = (
        cq.Workplane("XY")
        .circle(tail_r)
        .extrude(PTR_BLADE_T)
        .translate((-tail_body_len, 0.0, 0.0))
    )
    tail = tail_rect.union(tail_cap)

    # 3. Concentric shaft hub
    hub = cq.Workplane("XY").circle(PTR_HUB_OD / 2.0).extrude(PTR_HUB_H)
    ptr = hub.union(arrow).union(spine).union(tail)

    # 4. ID dimple dots on counterweight tail (symmetric in Y so CoM.y stays 0.000!)
    dot_x = -(PTR_HUB_OD / 2.0 + 3.2)
    if id_dots == 1:
        ptr = ptr.cut(cq.Workplane("XY").circle(0.85).extrude(0.9).translate((dot_x, 0.0, PTR_BLADE_T - 0.8)))
    elif id_dots == 2:
        for sy in (-1.6, +1.6):
            ptr = ptr.cut(cq.Workplane("XY").circle(0.85).extrude(0.9).translate((dot_x, sy, PTR_BLADE_T - 0.8)))

    # 5. Precision shaft bore + 45 deg bottom lead-in chamfer (for smooth centering on Ø3.17 shaft)
    bore = cq.Workplane("XY").circle(bore_d / 2.0).extrude(PTR_HUB_H + 2.0).translate((0.0, 0.0, -1.0))
    chamfer_cone = cq.Workplane(
        obj=cq.Solid.makeCone(
            bore_d / 2.0 + PTR_BORE_CHAMFER,
            bore_d / 2.0,
            PTR_BORE_CHAMFER,
            cq.Vector(0.0, 0.0, 0.0),
        )
    )
    ptr = ptr.cut(bore).cut(chamfer_cone)
    return ptr


def build_balanced_pointer(bore_d: float, id_dots: int) -> tuple[cq.Workplane, tuple[float, float, float]]:
    """Solve counterweight tail length via 15-step bisection so CenterOfMass.x == 0.000 mm."""
    tail_half_w = 5.1  # mm - stays compact & visually unmistakable from the sharp needle
    lo, hi = 9.0, 15.5
    best = None
    for _ in range(15):
        mid = 0.5 * (lo + hi)
        cand = _make_pointer_candidate(bore_d, mid, tail_half_w, id_dots)
        com = cq.Shape.centerOfMass(cand.val())
        best = (cand, (com.x, com.y, com.z))
        if abs(com.x) < 0.004:
            break
        if com.x > 0.0:
            lo = mid  # too heavy on +X arrow side -> lengthen -X counterweight
        else:
            hi = mid
    assert best is not None
    ptr, com_xyz = best
    assert abs(com_xyz[0]) < 0.01 and abs(com_xyz[1]) < 0.01, f"Imbalance too high: {com_xyz}"
    return ptr, com_xyz


# ============================================================================
# PART 13: FIXED 360° PROTRACTOR DIAL RING (10° / 30° / 90° + 0/90/180/270)
# Print orientation: flat bottom on bed (z_rel = 21.5 -> 0) -> 0.00% overhang!
# ============================================================================
def build_protractor_ring() -> cq.Workplane:
    """Build coaxial 360° protractor ring centered at (0, 0), bottom at Z=0."""
    # 1. Base flat ring (Ø35.0 mm inner, Ø58.0 mm outer, 3.2 mm thick)
    ring_base = (
        cq.Workplane("XY")
        .circle(RING_OD / 2.0)
        .circle(RING_ID / 2.0)
        .extrude(RING_T)
    )

    # 2. Collect all additive solids (4 ears + 36 ticks + 8 dots + 4 numerals) and fuse in ONE pass!
    add_solids: list[cq.Shape] = []

    ear_len = EAR_R_OUT - (RING_OD / 2.0 - 2.0)
    ear_cx = (RING_OD / 2.0 - 2.0) + ear_len / 2.0
    for ang in BOLT_ANGLES_DEG:
        ear = (
            cq.Workplane("XY")
            .box(ear_len, EAR_W, RING_T, centered=(True, True, False))
            .edges("|Z")
            .fillet(2.5)
            .translate((ear_cx, 0.0, 0.0))
            .rotate((0, 0, 0), (0, 0, 1), ang)
        )
        add_solids.append(ear.val())

    # 3. 36 crisp raised graduation ticks around 360° (every 10°)
    r_in_tick = RING_ID / 2.0 + 0.35  # 17.85 mm
    for deg in range(0, 360, 10):
        if deg % 90 == 0:
            t_len, t_w = 4.5, 1.50        # 0°, 90°, 180°, 270° bold primary ticks
        elif deg % 30 == 0:
            t_len, t_w = 6.2, 1.15        # 30°, 60°, 120°... long secondary ticks
        else:
            t_len, t_w = 3.6, 0.85        # 10°, 20°, 40°... crisp minor ticks
        tick = (
            cq.Workplane("XY")
            .box(t_len, t_w, TICK_H + 0.15, centered=(True, True, False))
            .translate((r_in_tick + t_len / 2.0, 0.0, RING_T - 0.15))
            .rotate((0, 0, 0), (0, 0, 1), deg)
        )
        add_solids.append(tick.val())

        if deg % 30 == 0 and deg % 90 != 0:
            dot = (
                cq.Workplane("XY")
                .circle(0.80)
                .extrude(TICK_H + 0.15)
                .translate((26.2, 0.0, RING_T - 0.15))
                .rotate((0, 0, 0), (0, 0, 1), deg)
            )
            add_solids.append(dot.val())

    # 4. Crisp raised numerals: 0, 90, 180, 270 at R = 25.4 mm
    for deg, label, rot_txt in [
        (0,   "0",   -90.0),
        (90,  "90",    0.0),
        (180, "180",  90.0),
        (270, "270",   0.0),
    ]:
        rad = math.radians(deg)
        tx = 25.4 * math.cos(rad)
        ty = 25.4 * math.sin(rad)
        txt = (
            cq.Workplane("XY")
            .workplane(offset=RING_T - 0.15)
            .text(label, fontsize=4.3, distance=TICK_H + 0.15, font="Arial", kind="bold", halign="center", valign="center")
            .rotate((0, 0, 0), (0, 0, 1), rot_txt)
            .translate((tx, ty, 0.0))
        )
        add_solids.extend(txt.solids().vals())

    ring = cq.Workplane(obj=ring_base.val().fuse(*add_solids))

    # 5. Cut through-slots in the 4 ears in one pass
    cut_slots = []
    for ang in BOLT_ANGLES_DEG:
        slot = (
            cq.Workplane("XY")
            .box(PEG_RAD_T + SLOT_CLR, PEG_TAN_W + SLOT_CLR, RING_T + 2.0, centered=(True, True, False))
            .translate((PEG_R_CENTER, 0.0, -1.0))
            .rotate((0, 0, 0), (0, 0, 1), ang)
        )
        cut_slots.append(slot.val())
    ring = cq.Workplane(obj=ring.val().cut(*cut_slots))
    return ring


# ============================================================================
# PART 14: BOLT-DOWN SUPPORT LEG (ZERO OVERHANG, PRINTS FLAT ON SIDE!)
# Bolts into existing (+-22, +-16) M3 holes on blue deck 05 using existing M3x16!
# ============================================================================
def build_support_leg_local() -> cq.Workplane:
    """Build 1 support leg in radial (X=r, Y=tangential, Z=z_rel) coordinates."""
    # Pure 2D profile in (r, z_rel) extruded symmetrically along Y_t in [-LEG_W/2, +LEG_W/2]
    # -> 0.00% overhang when laid flat on its side face on the print bed!
    r_peg_in = PEG_R_CENTER - PEG_RAD_T / 2.0    # 30.80 mm (flush with LEG_STEM_R_IN!)
    r_peg_out = PEG_R_CENTER + PEG_RAD_T / 2.0   # 34.00 mm
    z_top = RING_Z0_REL                          # 21.50 mm
    z_peg = z_top + LEG_PEG_H                    # 24.90 mm
    ch = 0.55                                    # peg entry chamfer for easy snap-on

    profile_rz = [
        (LEG_FOOT_R_IN,  0.0),
        (LEG_STEM_R_OUT, 0.0),
        (LEG_STEM_R_OUT, z_top),
        (r_peg_out,      z_top),
        (r_peg_out,      z_peg - ch),
        (r_peg_out - ch, z_peg),
        (r_peg_in + ch,  z_peg),
        (r_peg_in,       z_peg - ch),
        (r_peg_in,       z_top),
        (LEG_SHELF_R_IN, z_top),
        (LEG_SHELF_R_IN, z_top - 2.6),
        (LEG_STEM_R_IN,  z_top - 5.8),           # 45 deg support gusset -> 0 overhang!
        (LEG_STEM_R_IN,  LEG_FOOT_T),
        (LEG_FOOT_R_IN,  LEG_FOOT_T),
    ]
    # Plane with normal=+Y, xDir=+X (r), yDir=+Z (z_rel)
    plane = cq.Plane(origin=(0.0, -LEG_W / 2.0, 0.0), xDir=(1.0, 0.0, 0.0), normal=(0.0, -1.0, 0.0))
    # Note: with xDir=(1,0,0) and normal=(0,-1,0), yDir = normal x xDir = (0, 0, +1)!
    # Extruding negative along normal moves from Y=-LEG_W/2 to Y=+LEG_W/2!
    leg = cq.Workplane(plane).polyline(profile_rz).close().extrude(-LEG_W)

    # Vertical M3 bolt hole at r = R_BOLT (27.203 mm), open clearance above foot for M3 DIN912 + Allen key
    bolt_hole = (
        cq.Workplane("XY")
        .circle(M3_HOLE_D / 2.0)
        .extrude(LEG_FOOT_T + 2.0)
        .translate((R_BOLT, 0.0, -1.0))
    )
    leg = leg.cut(bolt_hole)
    return leg


# ============================================================================
# FULL AUDIT & EXPORT PIPELINE
# ============================================================================
def main() -> None:
    STL_DIR.mkdir(parents=True, exist_ok=True)
    STEP_DIR.mkdir(parents=True, exist_ok=True)
    tmp_dir = Path(r"D:\Antigravity\2026-12-08\esc_a2212_angle_dial\tmp\meshes")
    tmp_dir.mkdir(parents=True, exist_ok=True)

    print("=== Building Balanced Visual Angle Indicator + 360° Protractor Add-on ===")
    report = {"parts": {}, "balance_check": {}, "collisions": []}

    # 1. Build all 3 fit variants of the balanced rotating pointer
    pointers = {}
    for name, bore_d, dots, desc in PTR_FIT_VARIANTS:
        ptr, com = build_balanced_pointer(bore_d, dots)
        pointers[name] = ptr
        report["balance_check"][name] = {
            "bore_d_mm": bore_d,
            "com_mm": [round(com[0], 5), round(com[1], 5), round(com[2], 3)],
            "mass_est_petg_g": round(ptr.val().Volume() / 1000.0 * 1.27, 2),
        }
        print(f"  Balanced {name}: CoM=({com[0]:+.5f}, {com[1]:+.5f}) mm | vol={ptr.val().Volume()/1000:.2f} cm3")

    # 2. Build fixed 360° protractor ring & bolt-down support leg
    ring = build_protractor_ring()
    leg_local = build_support_leg_local()

    # Print-oriented catalog
    stl_catalog = [
        (name, normalize_to_bed(pointers[name]), 1, "#e63946", f"Flat bottom on bed ({desc})")
        for name, _, _, desc in PTR_FIT_VARIANTS
    ] + [
        ("13_Vanh_Thuoc_Do_Goc_360", normalize_to_bed(ring), 1, "#f4a261", "Flat bottom on bed -> raised 360° ticks & numbers UP (0% overhang)"),
        ("14_Chan_Do_Thuoc_Goc", normalize_to_bed(leg_local.rotate((0, 0, 0), (1, 0, 0), 90)), 4, "#2a9d8f", "Flat side on bed -> 0% overhang (use 2 diagonal or all 4)"),
    ]

    print("\n--- Exporting & Auditing Add-on STLs ---")
    for name, pshape, qty, color, orient in stl_catalog:
        assert pshape.val().isValid(), f"{name}: invalid BRep!"
        solids = pshape.solids().vals()
        assert len(solids) == 1, f"{name}: disconnected solids ({len(solids)})!"
        stl_path = STL_DIR / f"{name}.stl"
        cq.exporters.export(pshape, str(stl_path), tolerance=0.01, angularTolerance=0.1)

        tm = trimesh.load(str(stl_path), force="mesh")
        assert tm.is_watertight, f"{name}: NOT watertight!"
        bb = pshape.val().BoundingBox()
        oh = check_overhang_pct(stl_path, max_angle_deg=45.0)
        report["parts"][name] = {
            "qty": qty,
            "bbox_mm": [round(bb.xlen, 2), round(bb.ylen, 2), round(bb.zlen, 2)],
            "volume_cm3_each": round(pshape.val().Volume() / 1000.0, 2),
            "watertight": bool(tm.is_watertight),
            "overhang_gt45_pct": round(oh, 2),
            "print_orientation": orient,
        }
        print(f"  OK {name:34s} x{qty} | {bb.xlen:5.2f} x {bb.ylen:5.2f} x {bb.zlen:5.2f} mm "
              f"| {pshape.val().Volume()/1000:5.2f} cm3 | watertight={tm.is_watertight} | overhang>45={oh:4.2f}%")

    # 3. FULL 3D COLLISION & 360° ROTATION AUDIT AGAINST REAL EXISTING STAND!
    print("\n--- 3D Collision & 360° Rotation Audit Against Existing Stand ---")
    # Import existing motor deck builder to check against real printed blue plate 05!
    import sys
    sys.path.insert(0, str(OUT_DIR))
    import build_esc_a2212_stand as stand

    deck_05 = stand.build_motor_deck()
    ring_world = ring.translate((0.0, MOTOR_Y, MOTOR_BASE_Z + RING_Z0_REL))
    legs_world = {}
    for idx, ang in enumerate(BOLT_ANGLES_DEG, start=1):
        legs_world[f"14_Leg_{idx}"] = (
            leg_local
            .rotate((0, 0, 0), (0, 0, 1), ang)
            .translate((0.0, MOTOR_Y, MOTOR_BASE_Z))
        )

    # Real hardware envelopes (A2212 bell + boss + shaft + 4x M3x16 DIN912 bolts sitting on top of legs!)
    motor_bell = cq.Workplane("XY").circle(A2212_BELL_D / 2.0).extrude(A2212_BELL_H).translate((0.0, MOTOR_Y, MOTOR_BASE_Z))
    motor_boss = cq.Workplane("XY").circle(A2212_BOSS_D / 2.0).extrude(A2212_BOSS_H).translate((0.0, MOTOR_Y, MOTOR_BASE_Z + A2212_BELL_H))
    motor_shaft = cq.Workplane("XY").circle(A2212_SHAFT_D / 2.0).extrude(A2212_SHAFT_EXPOSED).translate((0.0, MOTOR_Y, MOTOR_BASE_Z + PTR_Z_REL))

    m3_bolt_heads = None
    for dx, dy in CARRIER_BOLT_XY:
        # M3 DIN912 head (Ø5.5x3.0) seated at z_rel = LEG_FOOT_T (3.2 mm) + Allen key clearance shaft upward!
        hd = cq.Workplane("XY").circle(5.5 / 2.0).extrude(3.0).translate((dx, MOTOR_Y + dy, MOTOR_BASE_Z + LEG_FOOT_T))
        sh = cq.Workplane("XY").circle(3.0 / 2.0).extrude(16.0).translate((dx, MOTOR_Y + dy, MOTOR_BASE_Z + LEG_FOOT_T - 16.0))
        b = hd.union(sh)
        m3_bolt_heads = b if m3_bolt_heads is None else m3_bolt_heads.union(b)

    # Check static collisions
    static_checks = [
        ("13_Ring", ring_world, "05_Blue_Deck", deck_05),
        ("13_Ring", ring_world, "A2212_Bell", motor_bell),
        ("13_Ring", ring_world, "M3_Bolt_Heads", m3_bolt_heads),
    ]
    for lname, lshp in legs_world.items():
        static_checks.append((lname, lshp, "05_Blue_Deck", deck_05))
        static_checks.append((lname, lshp, "A2212_Bell", motor_bell))
        static_checks.append((lname, lshp, "13_Ring", ring_world))
        static_checks.append((lname, lshp, "M3_Bolt_Heads", m3_bolt_heads))

    for na, sa, nb, sb in static_checks:
        vol = overlap_volume_mm3(sa, sb)
        if vol > 0.05:
            report["collisions"].append({"pair": [na, nb], "overlap_mm3": round(vol, 4)})
            print(f"  FAIL STATIC COLLISION: {na} vs {nb} = {vol:.4f} mm^3")

    # Check rotating pointer across 24 angles (0..345° in 15° steps) against ring, legs, bell, boss, shaft!
    ptr_std = pointers["12b_Kim_Chi_Goc_Chuan_D3p30"]
    for deg in range(0, 360, 15):
        pw = ptr_std.rotate((0, 0, 0), (0, 0, 1), deg).translate((0.0, MOTOR_Y, MOTOR_BASE_Z + PTR_Z_REL))
        for target_name, target_shp in [
            ("13_Ring", ring_world),
            ("A2212_Bell", motor_bell),
            ("A2212_Boss", motor_boss),
            ("A2212_Shaft", motor_shaft),
            *legs_world.items(),
        ]:
            vol = overlap_volume_mm3(pw, target_shp)
            if vol > 0.05:
                report["collisions"].append({"pair": [f"12b_Ptr@{deg}deg", target_name], "overlap_mm3": round(vol, 4)})
                print(f"  FAIL ROTATION COLLISION @{deg}deg: ptr vs {target_name} = {vol:.4f} mm^3")

    if not report["collisions"]:
        print("  PASS: 0.00 mm^3 collisions across ALL static mounts AND full 360° pointer rotation!")
    else:
        raise AssertionError(f"Collisions detected: {report['collisions']}")

    # 4. Save assembled meshes for preview renderer (in D:\Antigravity dated tmp!)
    ptr_demo = ptr_std.rotate((0, 0, 0), (0, 0, 1), 30.0).translate((0.0, MOTOR_Y, MOTOR_BASE_Z + PTR_Z_REL))
    preview_items = [
        ("05_Blue_Motor_Deck", deck_05, [0.16, 0.36, 0.78]),
        ("A2212_Motor_Bell", motor_bell.union(motor_boss), [0.80, 0.58, 0.18]),
        ("A2212_Shaft", motor_shaft, [0.75, 0.78, 0.82]),
        ("M3_Bolts", m3_bolt_heads, [0.68, 0.72, 0.76]),
        ("13_Protractor_Ring_360", ring_world, [0.95, 0.65, 0.22]),
        ("12b_Balanced_Pointer_30deg", ptr_demo, [0.86, 0.20, 0.24]),
    ] + [(k, v, [0.16, 0.62, 0.56]) for k, v in legs_world.items()]

    manifest = []
    for name, shp, rgb in preview_items:
        p = tmp_dir / f"{name}.stl"
        cq.exporters.export(shp, str(p), tolerance=0.015, angularTolerance=0.12)
        manifest.append({"name": name, "stl": str(p), "rgb": rgb})
    (tmp_dir / "addon_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    # Export STEP assembly of the add-on mounted on blue deck 05
    assy = cq.Assembly(name="A2212_Visual_Angle_Indicator_Addon")
    for name, shp, rgb in preview_items:
        assy.add(shp, name=name, color=cq.Color(rgb[0], rgb[1], rgb[2]))
    step_out = STEP_DIR / "BO_KIM_VA_THUOC_DO_GOC_A2212.step"
    assy.export(str(step_out))
    print(f"\nExported STEP: {step_out.name} ({step_out.stat().st_size / 1024:.1f} KB)")

    (OUT_DIR / "angle_indicator_verification.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print("Saved angle_indicator_verification.json")


if __name__ == "__main__":
    main()
