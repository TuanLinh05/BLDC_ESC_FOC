#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Parametric 3D-Printable Test Stand for DIY ESC PCB (150x200 mm) + A2212 BLDC Motor + MT6701 Sensor.
Target printer: Bambu Lab A1 (256x256x256 mm, 0.4 mm nozzle, PETG/PLA, ZERO supports).

Coordinate convention (assembled world frame, mm):
  Z = 0.0    : Desk / table surface
  X = 0.0    : Center of 150 mm ESC PCB width (PCB X in [-75.0, +75.0])
  Y = 0.0    : Center of 200 mm ESC PCB length (PCB Y in [-100.0, +100.0])
               -Y = Front open insertion end (3 electrolytic caps & DC input end)
               +Y = Rear positive end-stop wall
  Motor axis : (X = 0.0, Y = +25.0), pointing +Z (shaft UP, gold mount base DOWN at Z = 148.0)

Z-Stack summary:
  Z =   0.0 ..  10.0 : Base crossbars (front Y=-88, rear Y=+92; middle 160 mm completely open)
  Z =  50.0 ..  51.6 : ESC PCB (bottom at exact 50.0 mm = 5 cm off desk; caps UP, MCU DOWN)
  Z = 133.0 .. 142.0 : MT6701 coaxial carrier (81.4 mm clear vertical EMI separation above ESC PCB)
  Z = 139.0 .. 140.6 : MT6701 PCB (23x23x1.6 mm, M2 holes 18x18 mm, exact Antenna_V7 spec)
  Z = 140.6 .. 142.3 : MT6701 SOP-8 IC (1.7 mm height)
  Z = 142.0 .. 148.0 : Motor deck plate (6.0 mm main plate + 4.5 mm underside stiffening ribs)
  Z = 143.4 .. 148.0 : Magnet + E-clip below A2212 gold base (4.6 mm user-measured protrusion)
  Air gap            : 143.4 - 142.3 = 1.10 mm nominal (optimal 0.5..2.0 mm, tunable +0.5/+1.0 mm)
  Z = 148.0 .. 176.0 : A2212/13T 1000KV motor body (Ø28 mm bell, 16x19 mm M3 cross mount)
"""

from __future__ import annotations

import itertools
import json
import math
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

# ============================================================================
# PARAMETERS - All dimensions in mm
# ============================================================================
OUT_DIR = Path(__file__).resolve().parent
STL_DIR = OUT_DIR / "STL"
STEP_DIR = OUT_DIR / "STEP"

# --- 1. ESC Board (user-measured DIY 1-layer FR4 PCB) ---
ESC_PCB_W = 150.0             # mm - short edge inserted along Y
ESC_PCB_L = 200.0             # mm - long edge running along side rails
ESC_PCB_T = 1.6               # mm - FR4 board thickness
ESC_ELEVATION_Z = 50.0        # mm - underside of PCB height above desk (5 cm)
PCB_X_CLR_SIDE = 0.40         # mm - slide clearance per side (total inner width = 150.8 mm)
PCB_Z_SLOT_H = 2.30           # mm - vertical slot height (1.6 + 0.7 mm easy PETG slide)
PCB_Y_CLEAR = 0.40            # mm - rear stop clearance

# --- 2. Side Rails (Left & Right) ---
RAIL_WALL_T = 7.0             # mm - outer structural wall thickness
RAIL_SHELF_W = 5.0            # mm - bottom support shelf inward under PCB
RAIL_SHELF_T = 6.0            # mm - bottom shelf vertical thickness (Z = 44..50)
RAIL_TOP_LIP_W = 2.6          # mm - upper retaining lip inward over PCB
RAIL_TOP_Z = 57.0             # mm - top of rear C-channel rail
RAIL_Y_FRONT = -106.0         # mm - front rail extension (4 mm past PCB front for lock pin)
RAIL_Y_REAR = 106.4           # mm - rear rail outer end (6 mm solid stop behind Y=+100.4)
RAIL_CAP_CLEAR_Y = -35.0      # mm - Y < -35.0 (front 65 mm of PCB) is open-top for 3 big caps!
RAIL_RAMP_Y_END = -29.6       # mm - 45 deg ramp from Z=51.6 (-35.0) to Z=57.0 (-29.6)

# Derived X coordinates
X_INNER = ESC_PCB_W / 2.0 + PCB_X_CLR_SIDE      # 75.4 mm
X_OUTER = X_INNER + RAIL_WALL_T                 # 82.4 mm

# --- 3. Base Crossbars (Front & Rear, Z = 0..10 mm) ---
CROSSBAR_H = 10.0             # mm - height from Z=0
CROSSBAR_W = 18.0             # mm - Y width
CROSSBAR_Y_FRONT = -88.0      # mm - front crossbar center Y
CROSSBAR_Y_REAR = 92.0        # mm - rear crossbar center Y
MORTISE_DEPTH = 4.0           # mm - socket depth into 7.0 mm rail wall (3.0 mm outer wall remains)
MORTISE_CLR_Y = 0.20          # mm - clearance per side in Y
MORTISE_CLR_Z = 0.25          # mm - clearance on top in Z

# --- 4. Upper A-Frame Towers (Left & Right, symmetric -> identical part!) ---
MOTOR_Y = 25.0                # mm - Y coordinate of A2212 + MT6701 axis
TOWER_WALL_T = 8.0            # mm - outer truss thickness (|X| = 82.4 .. 90.4)
X_TOWER_OUTER = X_OUTER + TOWER_WALL_T          # 90.4 mm
TOWER_TOP_Z = 142.0           # mm - mating face supporting Motor Deck underside
TOWER_BASE_HALF_Y = 45.0      # mm - tower base Y in [MOTOR_Y-45, MOTOR_Y+45] = [-20, +70]
TOWER_TOP_HALF_Y = 29.0       # mm - tower top Y in [MOTOR_Y-29, MOTOR_Y+29] = [-4, +54]
TOWER_LEDGE_INWARD = 8.0      # mm - inward top shelf (|X| = 74.4 .. 90.4, total 16 mm wide)
TOWER_LEDGE_H = 12.0          # mm - vertical thickness of top mounting ledge (Z = 130..142)
TOWER_BASE_BOLTS_YZ = [       # 3x M3x16 bolts in wide triangle connecting Tower -> Rail
    (MOTOR_Y - 39.0, 18.0),   # (-14.0, 18.0)
    (MOTOR_Y + 39.0, 18.0),   # (+64.0, 18.0)
    (MOTOR_Y,        36.0),   # (+25.0, 36.0)
]
TOWER_TOP_BOLTS_Y = [MOTOR_Y - 17.0, MOTOR_Y + 17.0]  # Y = +8.0, +42.0 at |X| = 82.4

# --- 5. Top Motor Deck Plate (A2212/13T 1000KV, source: lkcg.vn + standard A2212 spec) ---
MOTOR_BASE_Z = 148.0          # mm - top flat face of deck = A2212 gold bottom face
DECK_T = MOTOR_BASE_Z - TOWER_TOP_Z             # 6.0 mm main plate (Z = 142.0 .. 148.0)
DECK_DEPTH_Y = 2.0 * TOWER_TOP_HALF_Y           # 58.0 mm (Y = -4.0 .. +54.0)
DECK_RIB_W = 5.0              # mm - stiffening rib thickness along front & rear edges
DECK_RIB_DROP = 4.5           # mm - downward stiffening rib (Z = 137.5 .. 142.0, total 10.5 mm)
DECK_RIB_HALF_X = 71.0        # mm - clears tower top ledges (|X| = 74.4) by 3.4 mm

# A2212 mechanical specs (source: lkcg.vn + user photo + 4.6 mm measured magnet)
A2212_BELL_D = 28.0           # mm - rotating outer bell diameter (27.5..28.0 mm)
A2212_BODY_H = 28.0           # mm - motor height excluding top output shaft
A2212_SHAFT_D = 3.17          # mm - output shaft diameter
A2212_SHAFT_H = 12.0          # mm - protruding top shaft length
A2212_HOLE_X_PITCH = 16.0     # mm - M3 cross pair along X (at +-8.0, 0)
A2212_HOLE_Y_PITCH = 19.0     # mm - M3 cross pair along Y (at 0, +-9.5)
A2212_MAGNET_DROP = 4.6       # mm - user-confirmed total height from gold mount face to magnet bottom
A2212_MAGNET_D = 6.0          # mm - conservative max magnet OD (covers both Ø4x2 and Ø6x2.5)
A2212_ECLIP_D = 6.5           # mm - shaft circlip envelope
MOTOR_BORE_TOP_D = 8.8        # mm - top flange bore (clears Ø6.5 E-clip & Ø6 magnet; 1.92 mm wall to M3!)
MOTOR_BORE_BOT_D = 9.2        # mm - lower bore (clears SOP-8 IC 5x6 mm cleanly)
MOTOR_CBORE_D = 6.2           # mm - M3 DIN912 head clearance (head Ø5.5 mm)
MOTOR_CBORE_DEPTH = 3.0       # mm - Z = 142.0..145.0 -> 3.0 mm solid flange (exact for M3x6!)

# --- 6. MT6701 Coaxial Sensor Carrier (source: Antenna_V7 STL 26 & 46 + MT6701CT datasheet) ---
MT_PCB_SIZE = 23.0            # mm - MT6701 23x23 mm square module
MT_PCB_T = 1.6                # mm - PCB thickness
MT_PCB_POCKET = 23.54         # mm - proven V7 carrier 46 pocket width (+0.27 mm/side)
MT_PCB_WALL_H = 1.5           # mm - 4-corner centering lip height above PCB bottom
MT_PCB_WALL_T = 2.4           # mm - corner wall thickness
MT_M2_PITCH = 18.0            # mm - 4x M2 holes at (+-9.0, +-9.0)
MT_IC_H = 1.7                 # mm - SOP-8 MT6701CT max package height (V7 verified)
MT_TARGET_AIRGAP = 1.10       # mm - nominal air gap (datasheet optimal: 1.0 mm, range 0.5..2.0 mm)

# Derived MT6701 Z stack (exact!)
Z_MAG_BOT = MOTOR_BASE_Z - A2212_MAGNET_DROP    # 143.40 mm
Z_IC_TOP = Z_MAG_BOT - MT_TARGET_AIRGAP         # 142.30 mm
Z_MT_PCB_TOP = Z_IC_TOP - MT_IC_H               # 140.60 mm
Z_MT_PCB_BOT = Z_MT_PCB_TOP - MT_PCB_T          # 139.00 mm
CARRIER_BOT_Z = 133.0                           # mm - flat bottom of carrier (6.0 mm solid floor)
CARRIER_TOP_Z = TOWER_TOP_Z                     # 142.00 mm - mates directly to underside of Motor Deck
CARRIER_BOLT_XY = [                             # 4x M3 bolts from top of Motor Deck into Carrier
    (-22.0, -16.0), (+22.0, -16.0),
    (-22.0, +16.0), (+22.0, +16.0),
]
CARRIER_HALF_X = 27.5         # mm - total X width = 55.0 mm
CARRIER_HALF_Y = 21.0         # mm - total Y depth = 42.0 mm (3.0 mm clear from deck ribs!)

# --- 7. Fastener Clearances & Captive Nut Pockets (PETG 0.4 mm nozzle, V7 verified) ---
M3_HOLE_D = 3.40              # mm - clearance through-hole for M3
M3_NUT_AF = 5.85              # mm - hex across flats for M3 nut (nominal 5.5 mm)
M3_NUT_THK = 2.80             # mm - captive slot thickness for M3 nut (nominal 2.4 mm)
M2_HOLE_D = 2.45              # mm - clearance through-hole for M2
M2_NUT_AF = 4.35              # mm - hex across flats for M2 brass nut (nominal 4.0 mm)
M2_NUT_THK = 2.00             # mm - captive slot thickness for M2 brass nut (nominal 1.6 mm)

# Front PCB lock pin
LOCK_PIN_Y = -103.0           # mm - center of removable front lock pin on Left rail
LOCK_PIN_X = -(X_INNER - RAIL_SHELF_W / 2.0)  # -72.9 mm (centered on left bottom shelf)
LOCK_PIN_SIZE = 3.6           # mm - square peg size (pocket = 4.0 mm -> 0.2 mm/side clearance)
LOCK_PIN_POCKET = 4.0         # mm - square socket in left rail shelf


# ============================================================================
# GEOMETRY HELPERS
# ============================================================================
def box_at(dx: float, dy: float, dz: float, cx: float, cy: float, z0: float) -> cq.Workplane:
    """Create a box centered in XY at (cx, cy) with bottom face at z0."""
    return (
        cq.Workplane("XY")
        .box(dx, dy, dz, centered=(True, True, False))
        .translate((cx, cy, z0))
    )


def cyl_z(d: float, h: float, cx: float, cy: float, z0: float) -> cq.Workplane:
    """Create a Z-axis cylinder centered at (cx, cy) from z0 to z0+h."""
    return (
        cq.Workplane("XY")
        .circle(d / 2.0)
        .extrude(h)
        .translate((cx, cy, z0))
    )


def cyl_axis(d: float, length: float, origin: tuple[float, float, float],
             normal: tuple[float, float, float]) -> cq.Workplane:
    """Create a cylinder along an arbitrary axis starting at origin."""
    return (
        cq.Workplane(cq.Plane(origin=origin, normal=normal))
        .circle(d / 2.0)
        .extrude(length)
    )


def hex_prism_axis(af: float, length: float, origin: tuple[float, float, float],
                   normal: tuple[float, float, float]) -> cq.Workplane:
    """Create a hexagonal prism with across-flats dimension `af` along `normal`."""
    circum_d = af / math.cos(math.pi / 6.0)
    return (
        cq.Workplane(cq.Plane(origin=origin, normal=normal))
        .polygon(6, circum_d)
        .extrude(length)
    )


def normalize_to_bed(shape: cq.Workplane) -> cq.Workplane:
    """Center shape in XY and place its lowest Z face cleanly on Z = 0."""
    bb = shape.val().BoundingBox()
    return shape.translate((-(bb.xmin + bb.xmax) / 2.0, -(bb.ymin + bb.ymax) / 2.0, -bb.zmin))


def yz_extrude_x(pts_yz: list[tuple[float, float]], x0: float, x1: float) -> cq.Workplane:
    """Extrude a closed 2D polygon defined in (Y, Z) from X=x0 to X=x1."""
    if x1 < x0:
        x0, x1 = x1, x0
    thickness = x1 - x0
    # Plane normal = +X, xDir = +Y, so local (u, v) = (Y, Z)
    plane = cq.Plane(origin=(x0, 0.0, 0.0), xDir=(0.0, 1.0, 0.0), normal=(1.0, 0.0, 0.0))
    return cq.Workplane(plane).polyline(pts_yz).close().extrude(thickness)


# ============================================================================
# PART 01 & 02: SIDE RAILS (LEFT & RIGHT)
# Print orientation: outer face (|X| = 82.4 mm) flat DOWN on build plate -> ZERO supports!
# ============================================================================
def build_side_rail(side: int) -> cq.Workplane:
    """Build Left (side=-1) or Right (side=+1) ESC board slide rail."""
    assert side in (-1, 1)
    x_in = side * X_INNER
    x_out = side * X_OUTER

    # 1. Main outer wall (stepped down at front Y < RAIL_CAP_CLEAR_Y for 3 big capacitors)
    wall_profile = [
        (RAIL_Y_FRONT, 0.0),
        (RAIL_Y_REAR, 0.0),
        (RAIL_Y_REAR, RAIL_TOP_Z),
        (RAIL_RAMP_Y_END, RAIL_TOP_Z),
        (RAIL_CAP_CLEAR_Y, ESC_ELEVATION_Z + ESC_PCB_T),
        (RAIL_Y_FRONT, ESC_ELEVATION_Z + ESC_PCB_T),
    ]
    rail = yz_extrude_x(wall_profile, x_in, x_out)

    # 2. Bottom PCB support shelf (full length, with 2 mm front entry bevel)
    x_shelf_tip = side * (X_INNER - RAIL_SHELF_W)
    shelf_z0 = ESC_ELEVATION_Z - RAIL_SHELF_T
    shelf_profile = [
        (RAIL_Y_FRONT, shelf_z0),
        (RAIL_Y_REAR, shelf_z0),
        (RAIL_Y_REAR, ESC_ELEVATION_Z),
        (RAIL_Y_FRONT + 2.0, ESC_ELEVATION_Z),
        (RAIL_Y_FRONT, ESC_ELEVATION_Z - 2.0),
    ]
    rail = rail.union(yz_extrude_x(shelf_profile, x_shelf_tip, x_in + side * 0.5))

    # 3. Upper PCB retaining lip (rear C-channel zone ONLY, with 2 mm entry chamfer)
    x_lip_tip = side * (X_INNER - RAIL_TOP_LIP_W)
    lip_z0 = ESC_ELEVATION_Z + PCB_Z_SLOT_H
    lip_profile = [
        (RAIL_RAMP_Y_END, lip_z0 + 1.6),
        (RAIL_RAMP_Y_END + 2.0, lip_z0),
        (RAIL_Y_REAR, lip_z0),
        (RAIL_Y_REAR, RAIL_TOP_Z),
        (RAIL_RAMP_Y_END, RAIL_TOP_Z),
    ]
    rail = rail.union(yz_extrude_x(lip_profile, x_lip_tip, x_in + side * 0.5))

    # 4. Rear positive end-stop block (stops PCB cleanly at Y = +100.4 mm)
    stop_y0 = ESC_PCB_L / 2.0 + PCB_Y_CLEAR
    stop_profile = [
        (stop_y0, shelf_z0),
        (RAIL_Y_REAR, shelf_z0),
        (RAIL_Y_REAR, RAIL_TOP_Z),
        (stop_y0, RAIL_TOP_Z),
    ]
    rail = rail.union(yz_extrude_x(stop_profile, x_shelf_tip, x_in + side * 0.5))

    # 5. Weight-saving & cooling windows in main wall (kept well away from all bolt bosses)
    #    Window A (front bay, between front crossbar Y=-88 and tower bolt Y=-14)
    win_a = (
        cq.Workplane(cq.Plane(origin=(x_out - side * (RAIL_WALL_T + 1.0), -49.0, 23.0),
                              xDir=(0.0, 1.0, 0.0), normal=(side, 0.0, 0.0)))
        .rect(42.0, 24.0)
        .extrude(RAIL_WALL_T + 2.0)
        .edges("|X")
        .fillet(5.0)
    )
    #    Window B (mid bay under tower triangle, safely between Y=-14/+64 and below Z=36)
    win_b = (
        cq.Workplane(cq.Plane(origin=(x_out - side * (RAIL_WALL_T + 1.0), MOTOR_Y, 17.0),
                              xDir=(0.0, 1.0, 0.0), normal=(side, 0.0, 0.0)))
        .rect(36.0, 14.0)
        .extrude(RAIL_WALL_T + 2.0)
        .edges("|X")
        .fillet(4.0)
    )
    rail = rail.cut(win_a).cut(win_b)

    # 6. Two mortise sockets + M3 holes for Front & Rear Base Crossbars (Z = 0..10 mm)
    for y_bar in (CROSSBAR_Y_FRONT, CROSSBAR_Y_REAR):
        x_mort_center = side * (X_INNER + MORTISE_DEPTH / 2.0 - 0.5)
        mort = box_at(
            MORTISE_DEPTH + 1.0,
            CROSSBAR_W + 2.0 * MORTISE_CLR_Y,
            CROSSBAR_H + MORTISE_CLR_Z + 0.5,
            x_mort_center,
            y_bar,
            -0.5,
        )
        rail = rail.cut(mort)
        # M3 through-hole from outer face into mortise
        rail = rail.cut(
            cyl_axis(
                M3_HOLE_D,
                RAIL_WALL_T + 4.0,
                (side * (X_INNER - 1.0), y_bar, CROSSBAR_H / 2.0),
                (side, 0.0, 0.0),
            )
        )

    # 7. Three M3 bolts + inner recessed hex nut traps for Upper A-Frame Tower
    nut_depth = 2.6
    for y_b, z_b in TOWER_BASE_BOLTS_YZ:
        rail = rail.cut(
            cyl_axis(
                M3_HOLE_D,
                RAIL_WALL_T + 4.0,
                (side * (X_INNER - 1.0), y_b, z_b),
                (side, 0.0, 0.0),
            )
        )
        # Hex nut recess on inner face (|X| = X_INNER .. X_INNER + nut_depth)
        rail = rail.cut(
            hex_prism_axis(
                M3_NUT_AF,
                nut_depth + 0.5,
                (side * (X_INNER - 0.5), y_b, z_b),
                (side, 0.0, 0.0),
            )
        )

    # 8. Front PCB retention lock-pin socket (Left rail only, where PCB edge has 0 components)
    if side == -1:
        pin_pocket = box_at(
            LOCK_PIN_POCKET,
            LOCK_PIN_POCKET,
            RAIL_SHELF_T + 2.0,
            LOCK_PIN_X,
            LOCK_PIN_Y,
            shelf_z0 - 1.0,
        )
        rail = rail.cut(pin_pocket)

    return rail


# ============================================================================
# PART 03: BASE CROSSBAR (QTY 2, IDENTICAL)
# Print orientation: Z=0 flat on build plate -> captive nut slots face straight UP, ZERO supports!
# ============================================================================
def build_base_crossbar(y_center: float = 0.0) -> cq.Workplane:
    """Build rigid rectangular crossbar locking rails to exact X_INNER = +-75.4 mm."""
    # Exact length butts against both mortise floors at |X| = X_INNER + MORTISE_DEPTH = 79.4 mm
    bar_len = 2.0 * (X_INNER + MORTISE_DEPTH)  # 158.8 mm
    bar = box_at(bar_len, CROSSBAR_W, CROSSBAR_H, 0.0, y_center, 0.0)

    # Chamfer top long edges slightly for clean handling
    bar = bar.edges(">Z and |X").chamfer(1.0)

    # End M3 bores + top-loaded captive M3 hex nut slots (for M3x16 bolts from rail outer face)
    nut_x_abs = X_INNER + MORTISE_DEPTH - 7.0  # 72.4 mm (7.0 mm inward from bar end)
    bore_depth = 16.0                          # extends to |X| = 63.4 (plenty of clearance for M3x16!)
    for s in (-1, 1):
        # Horizontal M3 bore from bar end inward
        bar = bar.cut(
            cyl_axis(
                M3_HOLE_D,
                bore_depth + 1.0,
                (s * (bar_len / 2.0 + 0.5), y_center, CROSSBAR_H / 2.0),
                (-s, 0.0, 0.0),
            )
        )
        # Top-drop captive M3 hex nut slot (opens straight UP to Z = CROSSBAR_H)
        nut_slot = box_at(
            M3_NUT_THK,
            M3_NUT_AF,
            CROSSBAR_H - 1.6 + 0.5,
            s * nut_x_abs,
            y_center,
            1.6,
        )
        bar = bar.cut(nut_slot)

    return bar


# ============================================================================
# PART 04: UPPER A-FRAME TOWER (QTY 2, SYMMETRIC & IDENTICAL!)
# Print orientation: outer face (|X| = 90.4 mm) flat DOWN on build plate -> ZERO supports!
# ============================================================================
def build_upper_tower(side: int) -> cq.Workplane:
    """Build Left (side=-1) or Right (side=+1) A-frame upper tower supporting Motor Deck."""
    assert side in (-1, 1)
    x_in = side * X_OUTER          # 82.4 mm (mates flat against outer face of side rail)
    x_out = side * X_TOWER_OUTER   # 90.4 mm (flat outer face -> build plate when printing)

    # 1. Outer A-frame truss silhouette (symmetric around Y = MOTOR_Y = +25.0 mm)
    y0_bot = MOTOR_Y - TOWER_BASE_HALF_Y   # -20.0 mm
    y1_bot = MOTOR_Y + TOWER_BASE_HALF_Y   # +70.0 mm
    y0_top = MOTOR_Y - TOWER_TOP_HALF_Y    #  -4.0 mm
    y1_top = MOTOR_Y + TOWER_TOP_HALF_Y    # +54.0 mm
    knee_z = 46.0                          # mm - straight vertical base zone against rail

    outer_pts = [
        (y0_bot, 0.0),
        (y1_bot, 0.0),
        (y1_bot, knee_z),
        (y1_top, TOWER_TOP_Z),
        (y0_top, TOWER_TOP_Z),
        (y0_bot, knee_z),
    ]
    tower = yz_extrude_x(outer_pts, x_in, x_out)

    # 2. Triangular truss lightening cutouts (keeping >= 12 mm solid leg beams & cross brace)
    #    Lower trapezoid opening (Z = 48 .. 88 mm)
    truss_low = [
        (MOTOR_Y - 29.0, 50.0),
        (MOTOR_Y + 29.0, 50.0),
        (MOTOR_Y + 22.0, 86.0),
        (MOTOR_Y - 22.0, 86.0),
    ]
    #    Upper trapezoid opening (Z = 98 .. 124 mm, cleanly below the Z=130 top ledge)
    truss_high = [
        (MOTOR_Y - 19.5, 98.0),
        (MOTOR_Y + 19.5, 98.0),
        (MOTOR_Y + 15.0, 124.0),
        (MOTOR_Y - 15.0, 124.0),
    ]
    for poly in (truss_low, truss_high):
        cut_solid = yz_extrude_x(poly, x_in - side * 1.0, x_out + side * 1.0).edges("|X").fillet(4.0)
        tower = tower.cut(cut_solid)

    # 3. Top inward mounting ledge (|X| = 74.4 .. 90.4 mm, Z = 130..142 mm)
    #    Extrudes straight UP from outer face when printed flat -> ZERO overhangs!
    x_ledge_in = side * (X_OUTER - TOWER_LEDGE_INWARD)  # 74.4 mm
    ledge_pts = [
        (y0_top, TOWER_TOP_Z - TOWER_LEDGE_H),
        (y1_top, TOWER_TOP_Z - TOWER_LEDGE_H),
        (y1_top, TOWER_TOP_Z),
        (y0_top, TOWER_TOP_Z),
    ]
    tower = tower.union(yz_extrude_x(ledge_pts, x_ledge_in, x_in + side * 0.5))

    # 4. Three base M3 clearance holes matching Rail bolt triangle
    for y_b, z_b in TOWER_BASE_BOLTS_YZ:
        tower = tower.cut(
            cyl_axis(
                M3_HOLE_D,
                TOWER_WALL_T + 4.0,
                (side * (X_OUTER - 1.0), y_b, z_b),
                (side, 0.0, 0.0),
            )
        )

    # 5. Two vertical M3 holes + inward-open captive M3 hex nut slots in top mounting ledge
    #    (M3x16 bolts drop DOWN from Motor Deck Z=148 through Z=142 into nuts at Z=134.2..137.0)
    nut_z0 = TOWER_TOP_Z - 7.8   # 134.2 mm (leaves 5.0 mm solid plastic above nut!)
    for y_b in TOWER_TOP_BOLTS_Y:
        tower = tower.cut(
            cyl_z(M3_HOLE_D, TOWER_LEDGE_H + 2.0, side * X_OUTER, y_b, TOWER_TOP_Z - TOWER_LEDGE_H - 1.0)
        )
        # Inward-open nut slot from |X| = X_OUTER + 3.0 inward through |X| = 74.4 (faces UP on print bed!)
        x_slot_outer = side * (X_OUTER + 3.1)
        x_slot_inner = side * (X_OUTER - TOWER_LEDGE_INWARD - 1.0)
        slot_cx = (x_slot_outer + x_slot_inner) / 2.0
        slot_dx = abs(x_slot_outer - x_slot_inner)
        nut_slot = box_at(slot_dx, M3_NUT_AF, M3_NUT_THK, slot_cx, y_b, nut_z0)
        tower = tower.cut(nut_slot)

    # 6. Integrated zip-tie cable management slots on front & rear legs
    #    (Left tower routes MT6701 sensor cable; Right tower routes 3-phase motor wires!)
    for z_tie, y_off in ((68.0, 31.5), (110.0, 23.0)):
        for sy in (-1, 1):
            tie = box_at(TOWER_WALL_T + 2.0, 3.2, 6.0, (x_in + x_out) / 2.0, MOTOR_Y + sy * y_off, z_tie - 3.0)
            tower = tower.cut(tie)

    return tower


# ============================================================================
# PART 05: TOP MOTOR DECK PLATE (A2212/13T 1000KV)
# Print orientation: TOP motor face (Z = 148.0 mm) flat DOWN on build plate!
# -> Underside counterbores, M2 head pockets, and stiffening ribs face STRAIGHT UP (ZERO supports!).
# ============================================================================
def build_motor_deck() -> cq.Workplane:
    """Build rigid top bridge plate mounting A2212 motor (top) & MT6701 carrier (bottom)."""
    deck_w = 2.0 * X_TOWER_OUTER  # 180.8 mm

    # 1. Main flat bridge plate (Z = 142.0 .. 148.0 mm, rounded outer corners)
    deck = (
        box_at(deck_w, DECK_DEPTH_Y, DECK_T, 0.0, MOTOR_Y, TOWER_TOP_Z)
        .edges("|Z")
        .fillet(4.0)
    )

    # 2. Underside longitudinal stiffening ribs (front & rear edges, Z = 137.5 .. 142.0 mm)
    #    Clear of tower top ledges (|X| = 74.4) and clear of MT6701 carrier (Y_rel = +-21.0)!
    rib_len = 2.0 * DECK_RIB_HALF_X  # 142.0 mm
    for sy in (-1, 1):
        ry = MOTOR_Y + sy * (DECK_DEPTH_Y / 2.0 - DECK_RIB_W / 2.0)
        rib = box_at(rib_len, DECK_RIB_W, DECK_RIB_DROP + 0.5, 0.0, ry, TOWER_TOP_Z - DECK_RIB_DROP)
        deck = deck.union(rib)

    # 3. Center bore for A2212 magnet (4.6 mm drop) + E-clip + MT6701 SOP-8 IC
    deck = deck.cut(cyl_z(MOTOR_BORE_TOP_D, DECK_T + 2.0, 0.0, MOTOR_Y, TOWER_TOP_Z - 1.0))

    # 4. Lower merged cross counterbore pocket (Z = 142.0 .. 145.0 mm) for:
    #    - 4x A2212 M3 motor screws (16x19 mm cross: (+-8.0, 0) and (0, +-9.5))
    #    - Lower Ø9.2 mm IC clearance bore
    #    Merging into a clean cross eliminates any thin <0.8 mm slivers while preserving
    #    100% of the 360° solid 3.0 mm bearing floor (Z = 145.0 .. 148.0 mm) under all 4 M3 heads!
    cb_z0 = TOWER_TOP_Z - 0.5
    cb_h = MOTOR_CBORE_DEPTH + 0.5
    deck = deck.cut(cyl_z(MOTOR_BORE_BOT_D, cb_h, 0.0, MOTOR_Y, cb_z0))
    motor_holes = [
        (-A2212_HOLE_X_PITCH / 2.0, 0.0),
        (+A2212_HOLE_X_PITCH / 2.0, 0.0),
        (0.0, -A2212_HOLE_Y_PITCH / 2.0),
        (0.0, +A2212_HOLE_Y_PITCH / 2.0),
    ]
    for dx, dy in motor_holes:
        # M3 shaft through-hole in solid 3.0 mm top flange
        deck = deck.cut(cyl_z(M3_HOLE_D, DECK_T + 2.0, dx, MOTOR_Y + dy, TOWER_TOP_Z - 1.0))
        # M3 head counterbore (3.0 mm deep -> M3x6 DIN912 sits 100% flush inside Z = 142..145!)
        deck = deck.cut(cyl_z(MOTOR_CBORE_D, cb_h, dx, MOTOR_Y + dy, cb_z0))
    # Connect inner tangents smoothly along X and Y so no razor-thin slivers exist between bore & cbore
    deck = deck.cut(box_at(A2212_HOLE_X_PITCH, MOTOR_CBORE_D, cb_h, 0.0, MOTOR_Y, cb_z0))
    deck = deck.cut(box_at(MOTOR_CBORE_D, A2212_HOLE_Y_PITCH, cb_h, 0.0, MOTOR_Y, cb_z0))

    # 5. Four underside M2 head clearance pockets at (+-9.0, +-9.0) mm
    #    (M2 DIN912 heads on MT6701 PCB rise to Z = 142.6 mm; pocket reaches Z = 143.8 mm -> +1.2 mm clear!)
    for sx, sy in itertools.product((-1, 1), repeat=2):
        deck = deck.cut(
            cyl_z(5.8, 1.8 + 0.5, sx * (MT_M2_PITCH / 2.0), MOTOR_Y + sy * (MT_M2_PITCH / 2.0), TOWER_TOP_Z - 0.5)
        )

    # 6. Four M3 through-holes for bolting MT6701 Carrier (06) from ABOVE (outside motor bell!)
    for dx, dy in CARRIER_BOLT_XY:
        deck = deck.cut(cyl_z(M3_HOLE_D, DECK_T + 2.0, dx, MOTOR_Y + dy, TOWER_TOP_Z - 1.0))

    # 7. Four M3 through-holes at left & right ends bolting Deck -> Upper Towers (04)
    for sx in (-1, 1):
        for y_b in TOWER_TOP_BOLTS_Y:
            deck = deck.cut(cyl_z(M3_HOLE_D, DECK_T + 2.0, sx * X_OUTER, y_b, TOWER_TOP_Z - 1.0))

    # 8. Dedicated EMI-separated wire routing slots:
    #    - Right side (+X = +44 mm): 3-phase motor wires (passes smoothly down Right tower!)
    #    - Left side  (-X = -44 mm): MT6701 I2C/SPI wires (passes smoothly down Left tower!)
    for sx in (-1, 1):
        wire_slot = (
            cq.Workplane("XY")
            .slot2D(16.0, 6.0, 90.0)
            .extrude(DECK_T + 2.0)
            .translate((sx * 46.0, MOTOR_Y, TOWER_TOP_Z - 1.0))
        )
        deck = deck.cut(wire_slot)
        # Paired zip-tie holes next to each wire slot
        for dy_t in (-11.0, +11.0):
            deck = deck.cut(box_at(3.5, 4.5, DECK_T + 2.0, sx * 56.0, MOTOR_Y + dy_t, TOWER_TOP_Z - 1.0))

    return deck


# ============================================================================
# PART 06: MT6701 COAXIAL SENSOR CARRIER (EXACT V7 23x23 mm SPEC)
# Print orientation: flat bottom (Z = 133.0 mm) DOWN on build plate -> ZERO supports!
# ============================================================================
def build_mt6701_carrier() -> cq.Workplane:
    """Build coaxial MT6701 carrier bolting underneath Motor Deck at (+-22, +-16) mm."""
    floor_h = Z_MT_PCB_BOT - CARRIER_BOT_Z  # 6.0 mm (Z = 133.0 .. 139.0)
    ear_h = CARRIER_TOP_Z - CARRIER_BOT_Z   # 9.0 mm (Z = 133.0 .. 142.0)
    half_p = MT_PCB_POCKET / 2.0            # 11.77 mm
    wt = MT_PCB_WALL_T                      # 2.4 mm
    cradle_w = 2.0 * (half_p + wt)          # 28.34 mm square center cradle

    # 1. Square center cradle (28.34x28.34 mm) + 4 sturdy horizontal bridge arms to corner ears
    #    Keeping +-Y faces of center cradle open at |Y_rel| = 14.17 mm lets all 4 M2 nut slots
    #    open straight out the front & rear edges for effortless M2 brass nut insertion!
    carrier = (
        box_at(cradle_w, cradle_w, floor_h, 0.0, MOTOR_Y, CARRIER_BOT_Z)
        .edges("|Z")
        .fillet(2.5)
    )
    for dx, dy in CARRIER_BOLT_XY:
        sx = 1 if dx > 0 else -1
        sy = 1 if dy > 0 else -1
        # Connecting bridge arm starts at |X|=11.8 (strictly outside M2 nut slot |X|<=11.18!)
        # while overlapping the 28.34 mm center cradle (|X|<=14.17) by 2.37 mm solid PETG.
        arm = box_at(10.8, 9.0, floor_h, sx * 17.2, MOTOR_Y + sy * 12.5, CARRIER_BOT_Z)
        # Raised M3 corner mounting boss rising from Z = 133.0 to Z = 142.0 mm
        boss = (
            box_at(11.0, 10.0, ear_h, dx, MOTOR_Y + dy, CARRIER_BOT_Z)
            .edges("|Z")
            .fillet(3.0)
        )
        carrier = carrier.union(arm).union(boss)

    # 2. Four-corner L-shaped PCB centering walls (exact V7 46 inner clearance 23.54x23.54 mm)
    #    Leaves 13.1 mm wide openings on ALL 4 sides for solder pads / headers!
    arm_len = 5.2
    for sx, sy in itertools.product((-1, 1), repeat=2):
        cx_x = sx * (half_p + wt - (arm_len + wt) / 2.0)
        cy_x = MOTOR_Y + sy * (half_p + wt / 2.0)
        wx = box_at(arm_len + wt, wt, MT_PCB_WALL_H + 0.5, cx_x, cy_x, Z_MT_PCB_BOT - 0.5)

        cx_y = sx * (half_p + wt / 2.0)
        cy_y = MOTOR_Y + sy * (half_p + wt - (arm_len + wt) / 2.0)
        wy = box_at(wt, arm_len + wt, MT_PCB_WALL_H + 0.5, cx_y, cy_y, Z_MT_PCB_BOT - 0.5)
        carrier = carrier.union(wx).union(wy)

    # 3. Plus-shaped open bottom window (mirrors Antenna_V7 STL 46!)
    #    Clears straight downward Dupont headers on ANY of the 4 edges (at +-8..9.8 mm)
    #    while preserving 4 robust corner shelves under the M2 bosses at (+-9.0, +-9.0)!
    win_x = box_at(19.6, 13.0, floor_h + 2.0, 0.0, MOTOR_Y, CARRIER_BOT_Z - 1.0)
    win_y = box_at(13.0, 19.6, floor_h + 2.0, 0.0, MOTOR_Y, CARRIER_BOT_Z - 1.0)
    carrier = carrier.cut(win_x).cut(win_y)

    # 4. Four M2 PCB screw holes at (+-9.0, +-9.0) + front/rear open captive M2 brass nut slots
    #    Each nut slot opens straight out through |Y_rel| = 14.17 mm (clear of M3 ears at |X| >= 16.5)!
    m2_nut_z0 = CARRIER_BOT_Z + 1.8  # Z = 134.8 .. 136.8 (2.2 mm solid plastic above nut!)
    for sx, sy in itertools.product((-1, 1), repeat=2):
        mx = sx * (MT_M2_PITCH / 2.0)
        my = MOTOR_Y + sy * (MT_M2_PITCH / 2.0)
        carrier = carrier.cut(cyl_z(M2_HOLE_D, floor_h + 2.0, mx, my, CARRIER_BOT_Z - 1.0))
        y_in_m2 = MOTOR_Y + sy * (MT_M2_PITCH / 2.0 - 2.3)
        y_out_m2 = MOTOR_Y + sy * (cradle_w / 2.0 + 3.5)
        carrier = carrier.cut(
            box_at(M2_NUT_AF, abs(y_out_m2 - y_in_m2), M2_NUT_THK, mx, (y_in_m2 + y_out_m2) / 2.0, m2_nut_z0)
        )

    # 5. Four M3 corner mounting holes + outward-open captive M3 hex nut slots
    m3_nut_z0 = CARRIER_BOT_Z + 3.0  # Z = 136.0 .. 138.8 (3.2 mm solid plastic above nut!)
    for dx, dy in CARRIER_BOLT_XY:
        sx = 1 if dx > 0 else -1
        carrier = carrier.cut(cyl_z(M3_HOLE_D, ear_h + 2.0, dx, MOTOR_Y + dy, CARRIER_BOT_Z - 1.0))
        x_in_n = sx * (abs(dx) - 3.1)
        x_out_n = sx * (CARRIER_HALF_X + 1.0)
        carrier = carrier.cut(
            box_at(abs(x_out_n - x_in_n), M3_NUT_AF, M3_NUT_THK, (x_in_n + x_out_n) / 2.0, MOTOR_Y + dy, m3_nut_z0)
        )

    return carrier


# ============================================================================
# PARTS 07..11: LOCK PIN, AIR-GAP SHIMS & WASHERS
# ============================================================================
def build_front_lock_pin() -> cq.Workplane:
    """Removable snap-in front retention pin locking ESC board inside Left rail."""
    peg_h = RAIL_SHELF_T + ESC_PCB_T + 1.5  # 9.1 mm total vertical peg
    peg = box_at(LOCK_PIN_SIZE, LOCK_PIN_SIZE, peg_h, LOCK_PIN_X, LOCK_PIN_Y, ESC_ELEVATION_Z - RAIL_SHELF_T)
    cap = (
        box_at(9.0, 5.6, 4.0, LOCK_PIN_X - 1.2, LOCK_PIN_Y - 0.3, ESC_ELEVATION_Z + ESC_PCB_T + 0.6)
        .edges("|Z")
        .fillet(1.4)
    )
    return peg.union(cap)


def build_shim_washer(od: float, id_: float, h: float, notch_count: int = 0) -> cq.Workplane:
    """Build precision calibration shim or insulating washer with optional edge ID notches."""
    w = cyl_z(od, h, 0.0, 0.0, 0.0).cut(cyl_z(id_, h + 2.0, 0.0, 0.0, -1.0))
    for i in range(notch_count):
        ang = math.radians(i * 45.0)
        nx = (od / 2.0) * math.cos(ang)
        ny = (od / 2.0) * math.sin(ang)
        w = w.cut(cyl_z(1.4, h + 2.0, nx, ny, -1.0))
    return w


# ============================================================================
# VIRTUAL HARDWARE ENVELOPES (for 3D collision audit & visual assembly preview)
# ============================================================================
def build_hardware_envelopes() -> dict[str, tuple[cq.Workplane, str]]:
    """Build realistic envelopes of ESC PCB, 3 big caps, A2212 motor+magnet, MT6701 PCB+IC+header."""
    hw: dict[str, tuple[cq.Workplane, str]] = {}

    # 1. ESC 150x200x1.6 mm FR4 board (bottom at Z = 50.0)
    esc_pcb = box_at(ESC_PCB_W, ESC_PCB_L, ESC_PCB_T, 0.0, 0.0, ESC_ELEVATION_Z)
    hw["ESC_PCB_150x200x1p6"] = (esc_pcb, "#9ab372")

    # 2. Three large electrolytic capacitors near front-right corner (from user photo 2)
    #    Positioned aggressively right up to the +X PCB edge (and slightly overhanging +2 mm!)
    #    to prove 100% clearance in the open-top front zone!
    caps = None
    for y_cap in (-90.0, -73.0, -56.0):
        c = cyl_z(15.0, 26.0, +69.5, y_cap, ESC_ELEVATION_Z + ESC_PCB_T)
        caps = c if caps is None else caps.union(c)
    hw["ESC_3x_Electrolytic_Caps"] = (caps, "#22252a")

    # 3. Under-PCB MCU / pin header envelope (proving 50 mm ground clearance!)
    mcu = box_at(32.0, 62.0, 16.0, -25.0, 5.0, ESC_ELEVATION_Z - 16.0)
    hw["ESC_Under_MCU_Envelope"] = (mcu, "#254e7a")

    # 4. A2212/13T 1000KV motor body + gold base + top shaft + 4.6 mm bottom magnet & E-clip
    bell = cyl_z(A2212_BELL_D, A2212_BODY_H, 0.0, MOTOR_Y, MOTOR_BASE_Z)
    shaft = cyl_z(A2212_SHAFT_D, A2212_SHAFT_H, 0.0, MOTOR_Y, MOTOR_BASE_Z + A2212_BODY_H)
    hw["A2212_Motor_Body"] = (bell.union(shaft), "#c8962e")

    magnet = cyl_z(A2212_MAGNET_D, A2212_MAGNET_DROP, 0.0, MOTOR_Y, Z_MAG_BOT)
    hw["A2212_Bottom_Magnet_4p6mm"] = (magnet, "#bfc7d0")

    # 5. MT6701 23x23x1.6 mm PCB + SOP-8 IC (1.7 mm) + downward Dupont header
    mt_pcb = box_at(MT_PCB_SIZE, MT_PCB_SIZE, MT_PCB_T, 0.0, MOTOR_Y, Z_MT_PCB_BOT)
    hw["MT6701_PCB_23x23"] = (mt_pcb, "#1a6850")

    mt_ic = box_at(5.0, 4.0, MT_IC_H, 0.0, MOTOR_Y, Z_MT_PCB_TOP)
    hw["MT6701_SOP8_IC"] = (mt_ic, "#2b2e34")

    mt_hdr = box_at(2.6, 13.0, 12.0, -8.0, MOTOR_Y, Z_MT_PCB_BOT - 12.0)
    hw["MT6701_Dupont_Header"] = (mt_hdr, "#30343b")

    # 6. Fastener envelopes (4x M3x6 motor screws + 4x M2x10 PCB screws)
    m3_motor_screws = None
    for dx, dy in [(-8.0, 0.0), (8.0, 0.0), (0.0, -9.5), (0.0, 9.5)]:
        head = cyl_z(5.5, 3.0, dx, MOTOR_Y + dy, MOTOR_BASE_Z - DECK_T)  # Z = 142..145
        shank = cyl_z(3.0, 6.0, dx, MOTOR_Y + dy, MOTOR_BASE_Z - 3.0)    # Z = 145..151 (3 mm into motor)
        sc = head.union(shank)
        m3_motor_screws = sc if m3_motor_screws is None else m3_motor_screws.union(sc)
    hw["Motor_4x_M3x6_DIN912"] = (m3_motor_screws, "#7d8894")

    m2_pcb_screws = None
    for sx, sy in itertools.product((-1, 1), repeat=2):
        mx = sx * (MT_M2_PITCH / 2.0)
        my = MOTOR_Y + sy * (MT_M2_PITCH / 2.0)
        head = cyl_z(3.8, 2.0, mx, my, Z_MT_PCB_TOP)  # Z = 140.6 .. 142.6 (clears 05 pockets at 143.8!)
        shank = cyl_z(2.0, 10.0, mx, my, Z_MT_PCB_TOP - 10.0)
        sc = head.union(shank)
        m2_pcb_screws = sc if m2_pcb_screws is None else m2_pcb_screws.union(sc)
    hw["MT6701_4x_M2x10_DIN912"] = (m2_pcb_screws, "#b89548")

    return hw


# ============================================================================
# AUTOMATED VERIFICATION & OVERHANG AUDIT
# ============================================================================
def check_overhang_pct(stl_path: Path, max_angle_deg: float = 45.0) -> float:
    """Compute percentage of mesh surface area with unsupported overhangs above bed (z > 0.5 mm)."""
    tm = trimesh.load(str(stl_path), force="mesh")
    normals = tm.face_normals
    areas = tm.area_faces
    centroids_z = tm.triangles_center[:, 2]

    # Ignore faces touching the print bed (z < 0.4 mm)
    above_bed = centroids_z > 0.4
    downward = (normals[:, 2] < -0.01) & above_bed
    if not downward.any():
        return 0.0

    # Angle of face normal from -Z: 0 deg = horizontal ceiling (90 deg overhang), 90 deg = vertical (0 deg overhang)
    cos_down = np.clip(-normals[downward, 2], -1.0, 1.0)
    angle_from_down = np.degrees(np.arccos(cos_down))
    overhang_from_vertical = 90.0 - angle_from_down
    bad = overhang_from_vertical > max_angle_deg
    return float(areas[downward][bad].sum() / areas.sum() * 100.0)


def overlap_volume_mm3(a: cq.Workplane, b: cq.Workplane) -> float:
    """Compute exact 3D BRep boolean intersection volume in mm^3."""
    ba = a.val().BoundingBox()
    bb = b.val().BoundingBox()
    if (ba.xmax <= bb.xmin + 1e-4 or bb.xmax <= ba.xmin + 1e-4 or
            ba.ymax <= bb.ymin + 1e-4 or bb.ymax <= ba.ymin + 1e-4 or
            ba.zmax <= bb.zmin + 1e-4 or bb.zmax <= ba.zmin + 1e-4):
        return 0.0
    inter = a.intersect(b)
    solids = inter.solids().vals()
    return float(sum(s.Volume() for s in solids))


# ============================================================================
# MAIN BUILD, EXPORT & VERIFICATION PIPELINE
# ============================================================================
def main() -> None:
    STL_DIR.mkdir(parents=True, exist_ok=True)
    STEP_DIR.mkdir(parents=True, exist_ok=True)

    print("=== Building ESC + A2212 + MT6701 Parametric Test Stand ===")
    # Sanity-check exact Z-stack invariants first
    assert abs(ESC_ELEVATION_Z - 50.0) < 1e-6
    assert abs(Z_MAG_BOT - (MOTOR_BASE_Z - 4.6)) < 1e-6
    assert 0.8 <= (Z_MAG_BOT - Z_IC_TOP) <= 1.5, f"Air gap out of optimal band: {Z_MAG_BOT - Z_IC_TOP}"
    assert Z_MT_PCB_BOT - (ESC_ELEVATION_Z + ESC_PCB_T) >= 80.0, "Insufficient EMI vertical separation!"
    print(f"Z-stack verified: ESC_bot={ESC_ELEVATION_Z:.1f} mm, Carrier_bot={CARRIER_BOT_Z:.1f} mm "
          f"(EMI gap={CARRIER_BOT_Z - (ESC_ELEVATION_Z + ESC_PCB_T):.1f} mm), "
          f"Motor_base={MOTOR_BASE_Z:.1f} mm, Magnet_bot={Z_MAG_BOT:.2f} mm, "
          f"IC_top={Z_IC_TOP:.2f} mm, AirGap={Z_MAG_BOT - Z_IC_TOP:.2f} mm")

    # Build all assembled parts (in world coordinates)
    rail_l = build_side_rail(-1)
    rail_r = build_side_rail(+1)
    bar_front = build_base_crossbar(CROSSBAR_Y_FRONT)
    bar_rear = build_base_crossbar(CROSSBAR_Y_REAR)
    tower_l = build_upper_tower(-1)
    tower_r = build_upper_tower(+1)
    # Prove mathematically that Left & Right towers are 100% identical symmetric parts
    tower_l_rot = tower_l.rotate((0.0, MOTOR_Y, 0.0), (0.0, MOTOR_Y, 1.0), 180.0)
    sym_diff = tower_l_rot.cut(tower_r).solids().vals()
    sym_diff_vol = sum(s.Volume() for s in sym_diff)
    assert sym_diff_vol < 0.01, f"Left/Right tower asymmetry detected: {sym_diff_vol:.4f} mm^3"
    print(f"  Tower L==R symmetry proven: diff={sym_diff_vol:.6f} mm^3 (100% identical part!)")
    motor_deck = build_motor_deck()
    mt_carrier = build_mt6701_carrier()
    lock_pin = build_front_lock_pin()

    shim_0p5 = build_shim_washer(10.0, M3_HOLE_D, 0.5, notch_count=0)
    shim_1p0 = build_shim_washer(10.0, M3_HOLE_D, 1.0, notch_count=1)
    washer_m3_2p0 = build_shim_washer(5.8, M3_HOLE_D, 2.0, notch_count=0)
    washer_m2_0p8 = build_shim_washer(4.8, M2_HOLE_D, 0.8, notch_count=0)

    # Print-oriented STL catalog: (name, print_shape, qty, color, notes)
    stl_parts = [
        ("01_Khung_Ray_Trai",
         normalize_to_bed(rail_l.rotate((0, 0, 0), (0, 1, 0), -90)),
         1, "#2f5d7c", "Outer face (-X) flat on bed"),
        ("02_Khung_Ray_Phai",
         normalize_to_bed(rail_r.rotate((0, 0, 0), (0, 1, 0), +90)),
         1, "#2f5d7c", "Outer face (+X) flat on bed"),
        ("03_Thanh_Giang_Day",
         normalize_to_bed(bar_front),
         2, "#467599", "Flat on Z=0, captive nut slots UP"),
        ("04_Tru_A_Tang_Tren",
         normalize_to_bed(tower_l.rotate((0, 0, 0), (0, 1, 0), -90)),
         2, "#d97b29", "Outer face flat on bed (symmetric Left=Right!)"),
        ("05_Tam_Ga_Motor_A2212",
         normalize_to_bed(motor_deck.rotate((0, 0, 0), (1, 0, 0), 180)),
         1, "#c44536", "Top motor face flat DOWN on bed -> counterbores & ribs UP"),
        ("06_Khay_Cam_Bien_MT6701",
         normalize_to_bed(mt_carrier),
         1, "#2e8b57", "Flat bottom on bed -> 23x23 pocket UP"),
        ("07_Chot_Chan_Board",
         normalize_to_bed(lock_pin.rotate((0, 0, 0), (1, 0, 0), 180)),
         1, "#e0a04c", "Flat cap DOWN on bed -> 0% overhang!"),
        ("08_Dem_MT6701_0p5mm",
         normalize_to_bed(shim_0p5),
         4, "#7b8a8b", "Flat on bed (+0.5 mm air-gap tuning shim)"),
        ("09_Dem_MT6701_1p0mm_1vach",
         normalize_to_bed(shim_1p0),
         4, "#7b8a8b", "Flat on bed (+1.0 mm air-gap tuning shim, 1 edge notch)"),
        ("10_Vong_Dem_Motor_M3_2mm",
         normalize_to_bed(washer_m3_2p0),
         4, "#95a5a6", "Flat on bed (optional spacer if using M3x8 motor screws)"),
        ("11_Vong_Dem_Cach_Dien_M2",
         normalize_to_bed(washer_m2_0p8),
         4, "#95a5a6", "Flat on bed (insulating washers under M2 heads on MT6701)"),
    ]

    # Export every STL and verify watertight + single-solid + overhang
    report = {"parts": {}, "collisions": [], "z_stack_mm": {
        "esc_pcb_bot": ESC_ELEVATION_Z,
        "esc_pcb_top": ESC_ELEVATION_Z + ESC_PCB_T,
        "carrier_bot": CARRIER_BOT_Z,
        "mt6701_pcb_bot": Z_MT_PCB_BOT,
        "mt6701_pcb_top": Z_MT_PCB_TOP,
        "mt6701_ic_top": Z_IC_TOP,
        "motor_deck_bot": TOWER_TOP_Z,
        "magnet_bot": Z_MAG_BOT,
        "motor_base_top": MOTOR_BASE_Z,
        "magnetic_air_gap": round(Z_MAG_BOT - Z_IC_TOP, 3),
        "emi_vertical_gap_pcb_to_carrier": round(CARRIER_BOT_Z - (ESC_ELEVATION_Z + ESC_PCB_T), 2),
        "emi_vertical_gap_pcb_to_ic": round(Z_IC_TOP - (ESC_ELEVATION_Z + ESC_PCB_T), 2),
    }}

    print("\n--- Exporting & Auditing STLs ---")
    for name, pshape, qty, color, orient in stl_parts:
        assert pshape.val().isValid(), f"{name}: invalid BRep solid!"
        solids = pshape.solids().vals()
        assert len(solids) == 1, f"{name}: disconnected geometry ({len(solids)} solids)!"

        stl_path = STL_DIR / f"{name}.stl"
        cq.exporters.export(pshape, str(stl_path), tolerance=0.01, angularTolerance=0.1)

        tm = trimesh.load(str(stl_path), force="mesh")
        assert tm.is_watertight, f"{name}: STL is NOT watertight!"
        bb = pshape.val().BoundingBox()
        vol_cm3 = pshape.val().Volume() / 1000.0
        overhang_pct = check_overhang_pct(stl_path, max_angle_deg=45.0)

        # Ensure fits Bambu Lab A1 (256x256x256 mm)
        assert bb.xlen <= 245.0 and bb.ylen <= 245.0 and bb.zlen <= 245.0, f"{name}: exceeds A1 bed!"

        report["parts"][name] = {
            "qty": qty,
            "bbox_mm": [round(bb.xlen, 2), round(bb.ylen, 2), round(bb.zlen, 2)],
            "volume_cm3_each": round(vol_cm3, 2),
            "watertight": bool(tm.is_watertight),
            "overhang_gt45_pct": round(overhang_pct, 2),
            "print_orientation": orient,
            "color": color,
        }
        print(f"  OK {name:26s} x{qty} | {bb.xlen:6.2f} x {bb.ylen:6.2f} x {bb.zlen:5.2f} mm "
              f"| {vol_cm3:5.1f} cm3 | watertight={tm.is_watertight} | overhang>45={overhang_pct:4.2f}%")

    # Verify full 3D assembly collision checks (printed vs printed, printed vs hardware!)
    print("\n--- 3D BRep Collision Audit ---")
    assembled_printed = {
        "01_Khung_Ray_Trai": rail_l,
        "02_Khung_Ray_Phai": rail_r,
        "03a_Thanh_Giang_Truoc": bar_front,
        "03b_Thanh_Giang_Sau": bar_rear,
        "04a_Tru_A_Trai": tower_l,
        "04b_Tru_A_Phai": tower_r,
        "05_Tam_Ga_Motor_A2212": motor_deck,
        "06_Khay_Cam_Bien_MT6701": mt_carrier,
        "07_Chot_Chan_Board": lock_pin,
    }
    hw_envelopes = build_hardware_envelopes()

    # Check printed vs printed (all pairs)
    p_names = list(assembled_printed.keys())
    for i in range(len(p_names)):
        for j in range(i + 1, len(p_names)):
            na, nb = p_names[i], p_names[j]
            vol = overlap_volume_mm3(assembled_printed[na], assembled_printed[nb])
            if vol > 0.05:
                report["collisions"].append({"pair": [na, nb], "overlap_mm3": round(vol, 4)})
                print(f"  FAIL COLLISION (printed-printed): {na} vs {nb} = {vol:.4f} mm^3")

    # Check printed vs hardware (all pairs; note Motor_4x_M3x6 intentionally threads into A2212_Motor_Body,
    # and M2 screws pass through MT6701_PCB; we only audit printed vs hardware here!)
    for p_name, p_shape in assembled_printed.items():
        for h_name, (h_shape, _) in hw_envelopes.items():
            vol = overlap_volume_mm3(p_shape, h_shape)
            if vol > 0.05:
                report["collisions"].append({"pair": [p_name, h_name], "overlap_mm3": round(vol, 4)})
                print(f"  FAIL COLLISION (printed-hardware): {p_name} vs {h_name} = {vol:.4f} mm^3")

    # Also verify critical hardware-vs-hardware pairs (magnet must not touch IC; motor screws must not touch MT6701!)
    for ha, hb in [
        ("A2212_Bottom_Magnet_4p6mm", "MT6701_SOP8_IC"),
        ("A2212_Bottom_Magnet_4p6mm", "MT6701_PCB_23x23"),
        ("Motor_4x_M3x6_DIN912", "MT6701_PCB_23x23"),
        ("Motor_4x_M3x6_DIN912", "MT6701_4x_M2x10_DIN912"),
        ("ESC_3x_Electrolytic_Caps", "MT6701_Dupont_Header"),
    ]:
        vol = overlap_volume_mm3(hw_envelopes[ha][0], hw_envelopes[hb][0])
        if vol > 0.05:
            report["collisions"].append({"pair": [ha, hb], "overlap_mm3": round(vol, 4)})
            print(f"  FAIL COLLISION (hardware-hardware): {ha} vs {hb} = {vol:.4f} mm^3")

    if not report["collisions"]:
        print("  PASS: 0.00 mm^3 collisions across ALL printed-printed, printed-hardware, and critical hardware pairs!")
    else:
        raise AssertionError(f"Collisions detected: {report['collisions']}")

    # Export full 3D assembly STEP (printed + reference hardware)
    print("\n--- Exporting Assembled STEP ---")
    assy = cq.Assembly(name="ESC_A2212_MT6701_Stand")
    color_map = {
        "01_Khung_Ray_Trai": cq.Color(0.18, 0.36, 0.49),
        "02_Khung_Ray_Phai": cq.Color(0.18, 0.36, 0.49),
        "03a_Thanh_Giang_Truoc": cq.Color(0.27, 0.46, 0.60),
        "03b_Thanh_Giang_Sau": cq.Color(0.27, 0.46, 0.60),
        "04a_Tru_A_Trai": cq.Color(0.85, 0.48, 0.16),
        "04b_Tru_A_Phai": cq.Color(0.85, 0.48, 0.16),
        "05_Tam_Ga_Motor_A2212": cq.Color(0.77, 0.27, 0.21),
        "06_Khay_Cam_Bien_MT6701": cq.Color(0.18, 0.55, 0.34),
        "07_Chot_Chan_Board": cq.Color(0.88, 0.63, 0.30),
    }
    for name, shp in assembled_printed.items():
        assy.add(shp, name=name, color=color_map[name])
    step_path = STEP_DIR / "MO_HINH_LAP_ESC_A2212_MT6701.step"
    assy.export(str(step_path))
    print(f"  Exported STEP: {step_path.name} ({step_path.stat().st_size / 1024:.1f} KB)")

    # Also save assembled meshes for preview renderer (in D:\Antigravity scratch tmp!)
    tmp_dir = Path(r"D:\Antigravity\2026-12-06\esc_a2212_stand\tmp\assembled_meshes")
    tmp_dir.mkdir(parents=True, exist_ok=True)
    meta_assy = []
    for name, shp in assembled_printed.items():
        p = tmp_dir / f"{name}.stl"
        cq.exporters.export(shp, str(p), tolerance=0.02, angularTolerance=0.15)
        c = color_map[name].toTuple()
        meta_assy.append({"name": name, "stl": str(p), "rgb": [c[0], c[1], c[2]], "kind": "printed"})
    for hname, (hshp, hexcol) in hw_envelopes.items():
        p = tmp_dir / f"HW_{hname}.stl"
        cq.exporters.export(hshp, str(p), tolerance=0.02, angularTolerance=0.15)
        r = int(hexcol[1:3], 16) / 255.0
        g = int(hexcol[3:5], 16) / 255.0
        b = int(hexcol[5:7], 16) / 255.0
        meta_assy.append({"name": hname, "stl": str(p), "rgb": [r, g, b], "kind": "hardware"})

    (tmp_dir / "assembly_manifest.json").write_text(json.dumps(meta_assy, indent=2), encoding="utf-8")
    (OUT_DIR / "verification_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"  Saved verification report: {OUT_DIR / 'verification_report.json'}")


if __name__ == "__main__":
    main()
