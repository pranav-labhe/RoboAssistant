#!/usr/bin/env python3
"""
Native Parametric B-Rep FreeCAD CAD Generator for Robo V3 (FDM-Native)
=======================================================================
Builds `robo_v3_fdm.FCStd` (editable source CAD project) + clean `.STEP` backups
from `measurements.json` using FreeCAD 1.1 OpenCASCADE (`Part` + `Spreadsheet`).

Key V3 FDM-Native Architecture:
  - Soft-Industrial rounded-TV Head (86x46x62) + Tapered Torso (100x74x100)
  - 1:1 true square 24.4 x 24.4 mm visible display window centered in visor
  - Symmetrical flush 7-hole perforated acoustic ear-caps (INMP441 behind Left +X ear)
  - Flat upward-facing coral top button cap over 6x6 tactile switch shelf
  - Open-back Neck U-channel (18 x 16 mm) — lay already-wired 204 mm harness in by hand
  - Low front SUNVOICE 3740 speaker (54.4 x 54.4 mm fence) magnetically separated
    from upper horizontal ESP32-S3 bay (Z_pcb=125 mm, dual USB-C out upper back)
  - Dedicated electrically-isolated Left-lane walled cradles for BOTH 3V3 & GND
    6-pin multipin hubs (+1.5 mm margin, 5.6 mm solid plastic divider)
  - Dedicated right-rear MAX98357A Amp bay (clear of Ø45.2 mm speaker magnet)
  - Internal vertical wire-retaining C-posts + JST speaker coupler cradle (0 overhangs)
  - Coaxial independent Leg Columns + Track Pods (N20 motor bay + 360-deg pivot scope)
  - Bent mechanical arms + gripper claws on push-fit rotating shoulder hubs

Run via FreeCADCmd:
  FreeCADCmd.exe c:\\Robo\\cad\\v3_robo\\build_robo_v3_fcstd.py
"""

from __future__ import annotations

import json
import math
import os
import time
import FreeCAD as App
import Part

HERE = os.path.dirname(os.path.abspath(globals().get("__file__", r"c:\Robo\cad\v3_robo\build_robo_v3_fcstd.py")))
MEAS_PATH = os.path.join(HERE, "measurements.json")
FCSTD_PATH = os.path.join(HERE, "robo_v3_fdm.FCStd")
STEP_DIR = os.path.join(HERE, "step")


# ---------------------------------------------------------------------------
# B-Rep Primitive Helpers
# ---------------------------------------------------------------------------

def make_box_c(cx: float, cy: float, cz: float, sx: float, sy: float, sz: float) -> Part.Shape:
    return Part.makeBox(
        float(sx),
        float(sy),
        float(sz),
        App.Vector(cx - sx * 0.5, cy - sy * 0.5, cz - sz * 0.5),
    )


def make_cyl_x(cx: float, cy: float, cz: float, radius: float, length: float) -> Part.Shape:
    return Part.makeCylinder(
        float(radius),
        float(length),
        App.Vector(cx - length * 0.5, cy, cz),
        App.Vector(1, 0, 0),
    )


def make_cyl_y(cx: float, cy: float, cz: float, radius: float, length: float) -> Part.Shape:
    return Part.makeCylinder(
        float(radius),
        float(length),
        App.Vector(cx, cy - length * 0.5, cz),
        App.Vector(0, 1, 0),
    )


def make_cyl_z(cx: float, cy: float, cz: float, radius: float, length: float) -> Part.Shape:
    return Part.makeCylinder(
        float(radius),
        float(length),
        App.Vector(cx, cy, cz - length * 0.5),
        App.Vector(0, 0, 1),
    )


def make_teardrop_x(cx: float, cy: float, cz: float, radius: float, length: float, apex_dir_y: float = 1.0) -> Part.Shape:
    """Horizontal X-axis cylinder with 41-deg overhang teardrop peak along +Y (or -Y) for support-free FDM holes."""
    cyl = make_cyl_x(cx, cy, cz, radius, length)
    phi = math.radians(49.0)  # tangent face slope from vertical = 90 - 49 = 41 deg < 45 deg
    yc = radius * math.cos(phi)
    zc = radius * math.sin(phi)
    apex_y = cy + apex_dir_y * (radius / math.cos(phi))
    x0 = cx - length * 0.5
    p1 = App.Vector(x0, cy + apex_dir_y * yc, cz + zc)
    p2 = App.Vector(x0, apex_y, cz)
    p3 = App.Vector(x0, cy + apex_dir_y * yc, cz - zc)
    tri = Part.Face(Part.Wire([Part.makeLine(p1, p2), Part.makeLine(p2, p3), Part.makeLine(p3, p1)]))
    prism = tri.extrude(App.Vector(float(length), 0.0, 0.0))
    return cyl.fuse(prism)


def make_teardrop_z(cx: float, cy: float, cz: float, radius: float, length: float, apex_dir_y: float = 1.0) -> Part.Shape:
    """Vertical Z-axis cylinder with 42-deg overhang teardrop peak along +Y for support-free horizontal-wall holes."""
    cyl = make_cyl_z(cx, cy, cz, radius, length)
    phi = math.radians(48.0)  # tangent face slope = 42 deg < 45 deg, peak stays hidden under Top_Button_Cap
    yc = radius * math.cos(phi)
    xc = radius * math.sin(phi)
    apex_y = cy + apex_dir_y * (radius / math.cos(phi))
    z0 = cz - length * 0.5
    p1 = App.Vector(cx + xc, cy + apex_dir_y * yc, z0)
    p2 = App.Vector(cx, apex_y, z0)
    p3 = App.Vector(cx - xc, cy + apex_dir_y * yc, z0)
    tri = Part.Face(Part.Wire([Part.makeLine(p1, p2), Part.makeLine(p2, p3), Part.makeLine(p3, p1)]))
    prism = tri.extrude(App.Vector(0.0, 0.0, float(length)))
    return cyl.fuse(prism)


def make_round_rect_wire_xz(cx: float, y: float, cz: float, sx: float, sz: float, r: float) -> Part.Wire:
    hx = sx * 0.5
    hz = sz * 0.5
    r = min(float(r), hx - 0.05, hz - 0.05)
    pts = [
        App.Vector(cx - hx + r, y, cz - hz),
        App.Vector(cx + hx - r, y, cz - hz),
        App.Vector(cx + hx, y, cz - hz + r),
        App.Vector(cx + hx, y, cz + hz - r),
        App.Vector(cx + hx - r, y, cz + hz),
        App.Vector(cx - hx + r, y, cz + hz),
        App.Vector(cx - hx, y, cz + hz - r),
        App.Vector(cx - hx, y, cz - hz + r),
    ]
    c_arcs = [
        App.Vector(cx + hx - r + r * math.cos(-math.pi / 4), y, cz - hz + r + r * math.sin(-math.pi / 4)),
        App.Vector(cx + hx - r + r * math.cos(math.pi / 4), y, cz + hz - r + r * math.sin(math.pi / 4)),
        App.Vector(cx - hx + r + r * math.cos(3 * math.pi / 4), y, cz + hz - r + r * math.sin(3 * math.pi / 4)),
        App.Vector(cx - hx + r + r * math.cos(5 * math.pi / 4), y, cz - hz + r + r * math.sin(5 * math.pi / 4)),
    ]
    edges = [
        Part.makeLine(pts[0], pts[1]),
        Part.Arc(pts[1], c_arcs[0], pts[2]).toShape(),
        Part.makeLine(pts[2], pts[3]),
        Part.Arc(pts[3], c_arcs[1], pts[4]).toShape(),
        Part.makeLine(pts[4], pts[5]),
        Part.Arc(pts[5], c_arcs[2], pts[6]).toShape(),
        Part.makeLine(pts[6], pts[7]),
        Part.Arc(pts[7], c_arcs[3], pts[0]).toShape(),
    ]
    return Part.Wire(edges)


def make_round_prism_y(cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, r: float) -> Part.Shape:
    face = Part.Face(make_round_rect_wire_xz(cx, cy - sy * 0.5, cz, sx, sz, r))
    return face.extrude(App.Vector(0.0, float(sy), 0.0))


def _pillow_steps(cham: float) -> list[tuple[float, float]]:
    """3-step rounded pillow bevel schedule: (dx_inset, dy_offset) with max overhang <= 39 deg (< 45 deg)."""
    c = float(cham)
    return [
        (c, 0.0),
        (0.58 * c, 0.52 * c),
        (0.20 * c, 1.04 * c),
        (0.0, 1.44 * c),
    ]


def make_chamfered_box_y(
    cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, r: float, cham_front: float, cham_back: float = 0.0
) -> Part.Shape:
    """Rounded-rectangle XZ box with smooth 3-step <=39-deg pillowed front/back curves (0 FDM overhangs)."""
    y0 = cy - sy * 0.5
    y1 = cy + sy * 0.5
    wires = []
    if cham_front > 0.05:
        for dx, dy in _pillow_steps(cham_front):
            wires.append(make_round_rect_wire_xz(cx, y0 + dy, cz, sx - 2.0 * dx, sz - 2.0 * dx, max(1.0, r - dx)))
    else:
        wires.append(make_round_rect_wire_xz(cx, y0, cz, sx, sz, r))

    if cham_back > 0.05:
        for dx, dy in reversed(_pillow_steps(cham_back)):
            wires.append(make_round_rect_wire_xz(cx, y1 - dy, cz, sx - 2.0 * dx, sz - 2.0 * dx, max(1.0, r - dx)))
    else:
        wires.append(make_round_rect_wire_xz(cx, y1, cz, sx, sz, r))
    return Part.makeLoft(wires, True, True)


def make_pointed_slot_z(cx: float, cy: float, cz: float, sx: float, sy_rect: float, sz: float, slope: float = 1.4) -> Part.Shape:
    """Rectangular XY cutout extending along Z whose +Y ceiling tapers at ~35.5 deg to a V-peak (0 FDM overhangs)."""
    hx = float(sx) * 0.5
    hy = float(sy_rect) * 0.5
    y0 = cy - hy
    y1 = cy + hy
    tip_y = y1 + hx * float(slope)
    z0 = cz - sz * 0.5
    pts = [
        App.Vector(cx - hx, y0, z0),
        App.Vector(cx + hx, y0, z0),
        App.Vector(cx + hx, y1, z0),
        App.Vector(cx, tip_y, z0),
        App.Vector(cx - hx, y1, z0),
        App.Vector(cx - hx, y0, z0),
    ]
    return Part.Face(Part.makePolygon(pts)).extrude(App.Vector(0.0, 0.0, float(sz)))


def make_round_trapezoid_wire_xz(y: float, w_bot: float, w_top: float, z0: float, z1: float, r: float) -> Part.Wire:
    """Symmetric rounded trapezoid wire in XZ plane with exact G1 tangent corner arcs."""
    hxb = w_bot * 0.5
    hxt = w_top * 0.5
    H = z1 - z0
    dx = hxb - hxt
    L = math.hypot(dx, H)
    # Inward unit normal of right slanted side (from (hxb, z0) to (hxt, z1))
    # Tangent dir t = (-dx/L, H/L), inward normal n_in = (-H/L, -dx/L)
    n_x = -H / L
    n_z = -dx / L

    # Corner arc center offset inward by r from z0/z1 and right slanted line:
    # Bottom-right center: z_c = z0 + r; solve ((x_c - hxb)*(-H) + (r)*(-dx)) = -r * L?
    # Distance from (x_c, z0+r) along (-n_x, -n_z) to slanted line = r -> ((x_c - hxb)*n_x + r*n_z) = +r
    # So x_c = hxb + r*(1 - n_z)/n_x
    cbr_x = hxb + r * (1.0 - n_z) / n_x
    cbr_z = z0 + r
    tbr_bot = (cbr_x, z0)
    tbr_side = (cbr_x - r * n_x, cbr_z - r * n_z)
    a_br = math.atan2(-1.0, 0.0)
    b_br = math.atan2(-n_z, -n_x)
    if b_br < a_br:
        b_br += 2 * math.pi
    m_br = 0.5 * (a_br + b_br)
    mbr = (cbr_x + r * math.cos(m_br), cbr_z + r * math.sin(m_br))

    # Top-right center: z_c = z1 - r; (x_c - hxt)*n_x + (-r)*n_z = r -> x_c = hxt + r*(1 + n_z)/n_x
    ctr_x = hxt + r * (1.0 + n_z) / n_x
    ctr_z = z1 - r
    ttr_top = (ctr_x, z1)
    ttr_side = (ctr_x - r * n_x, ctr_z - r * n_z)
    a_tr = math.atan2(-n_z, -n_x)
    b_tr = math.pi * 0.5
    if b_tr < a_tr:
        b_tr += 2 * math.pi
    m_tr = 0.5 * (a_tr + b_tr)
    mtr = (ctr_x + r * math.cos(m_tr), ctr_z + r * math.sin(m_tr))

    def V(pt):
        return App.Vector(pt[0], y, pt[1])

    def Vm(pt):
        return App.Vector(-pt[0], y, pt[1])

    edges = [
        Part.makeLine(Vm(tbr_bot), V(tbr_bot)),
        Part.Arc(V(tbr_bot), V(mbr), V(tbr_side)).toShape(),
        Part.makeLine(V(tbr_side), V(ttr_side)),
        Part.Arc(V(ttr_side), V(mtr), V(ttr_top)).toShape(),
        Part.makeLine(V(ttr_top), Vm(ttr_top)),
        Part.Arc(Vm(ttr_top), Vm(mtr), Vm(ttr_side)).toShape(),
        Part.makeLine(Vm(ttr_side), Vm(tbr_side)),
        Part.Arc(Vm(tbr_side), Vm(mbr), Vm(tbr_bot)).toShape(),
    ]
    return Part.Wire(edges)


def make_chamfered_trapezoid_y(
    y0: float, y1: float, w_bot: float, w_top: float, z0: float, z1: float, r: float, cham_front: float, cham_back: float = 0.0
) -> Part.Shape:
    wires = []
    if cham_front > 0.05:
        for dx, dy in _pillow_steps(cham_front):
            wires.append(make_round_trapezoid_wire_xz(y0 + dy, w_bot - 2 * dx, w_top - 2 * dx, z0 + dx, z1 - dx, max(1.0, r - dx)))
    else:
        wires.append(make_round_trapezoid_wire_xz(y0, w_bot, w_top, z0, z1, r))

    if cham_back > 0.05:
        for dx, dy in reversed(_pillow_steps(cham_back)):
            wires.append(make_round_trapezoid_wire_xz(y1 - dy, w_bot - 2 * dx, w_top - 2 * dx, z0 + dx, z1 - dx, max(1.0, r - dx)))
    else:
        wires.append(make_round_trapezoid_wire_xz(y1, w_bot, w_top, z0, z1, r))
    return Part.makeLoft(wires, True, True)


def make_round_prism_z(cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, r: float) -> Part.Shape:
    hx = sx * 0.5
    hy = sy * 0.5
    r = min(float(r), hx - 0.05, hy - 0.05)
    z0 = cz - sz * 0.5
    pts = [
        App.Vector(cx - hx + r, cy - hy, z0),
        App.Vector(cx + hx - r, cy - hy, z0),
        App.Vector(cx + hx, cy - hy + r, z0),
        App.Vector(cx + hx, cy + hy - r, z0),
        App.Vector(cx + hx - r, cy + hy, z0),
        App.Vector(cx - hx + r, cy + hy, z0),
        App.Vector(cx - hx, cy + hy - r, z0),
        App.Vector(cx - hx, cy - hy + r, z0),
    ]
    c_arcs = [
        App.Vector(cx + hx - r + r * math.cos(-math.pi / 4), cy - hy + r + r * math.sin(-math.pi / 4), z0),
        App.Vector(cx + hx - r + r * math.cos(math.pi / 4), cy + hy - r + r * math.sin(math.pi / 4), z0),
        App.Vector(cx - hx + r + r * math.cos(3 * math.pi / 4), cy + hy - r + r * math.sin(3 * math.pi / 4), z0),
        App.Vector(cx - hx + r + r * math.cos(5 * math.pi / 4), cy - hy + r + r * math.sin(5 * math.pi / 4), z0),
    ]
    edges = [
        Part.makeLine(pts[0], pts[1]),
        Part.Arc(pts[1], c_arcs[0], pts[2]).toShape(),
        Part.makeLine(pts[2], pts[3]),
        Part.Arc(pts[3], c_arcs[1], pts[4]).toShape(),
        Part.makeLine(pts[4], pts[5]),
        Part.Arc(pts[5], c_arcs[2], pts[6]).toShape(),
        Part.makeLine(pts[6], pts[7]),
        Part.Arc(pts[7], c_arcs[3], pts[0]).toShape(),
    ]
    face = Part.Face(Part.Wire(edges))
    return face.extrude(App.Vector(0.0, 0.0, float(sz)))


def fuse_all(shapes: list[Part.Shape]) -> Part.Shape:
    res = shapes[0]
    for s in shapes[1:]:
        res = res.fuse(s)
    return res


def cut_all(base: Part.Shape, cutters: list[Part.Shape]) -> Part.Shape:
    if not cutters:
        return base
    return base.cut(fuse_all(cutters) if len(cutters) > 1 else cutters[0])


# ---------------------------------------------------------------------------
# Derived Parametric Geometry Layout (With +1.5 mm Open Slip Margins)
# ---------------------------------------------------------------------------

def build_design_data(cfg: dict) -> dict:
    slip = float(cfg["clearance_slip"])
    jclr = float(cfg["joint_clearance"])
    w = float(cfg["wall_thickness"])

    hc = cfg["head"]
    nc = cfg["neck"]
    tc = cfg["torso"]
    lc = cfg["legs_and_tracks"]
    ac = cfg["arms"]

    # Head coordinates (Big pillowed head wider than torso shoulders)
    h_w, h_d, h_h = float(hc["width"]), float(hc["depth"]), float(hc["height"])
    h_z0, h_z1 = float(hc["z_min"]), float(hc["z_max"])
    h_zc = 0.5 * (h_z0 + h_z1)
    h_y0, h_y1 = -h_d * 0.5, +h_d * 0.5
    h_front_t = 2.0

    # Display GMT130 inside Head: 24.4 x 24.4 true square window centered inside black pill visor
    dc = cfg["display_gmt130"]
    disp_w, disp_h = float(dc["pcb_w"]), float(dc["pcb_h"])
    disp_t = float(dc["total_thickness"])
    disp_plug = float(dc["plug_depth_behind_pcb"])
    disp_win_w, disp_win_h = float(dc["window_opening_w"]), float(dc["window_opening_h"])
    disp_win_cz = 172.25
    disp_pcb_cz = disp_win_cz - 0.5 * (float(dc["top_blue_strip"]) - float(dc["bottom_blue_chin"]))
    disp_y_front = h_y0 + h_front_t + 0.2  # -22.8

    # Top Switch & Cap inside Head roof
    sc = cfg["top_switch"]
    sw_bw, sw_bd, sw_bh = float(sc["body_w"]), float(sc["body_d"]), float(sc["body_h"])
    sw_leg_span, sw_leg_z = float(sc["leg_span_w"]), float(sc["leg_len_z"])
    sw_cy = -7.5
    sw_bot_z = 195.8
    sw_cz = sw_bot_z + sw_bh * 0.5
    sw_act_top_z = sw_bot_z + float(sc["body_plus_button_h"])  # 200.7

    # INMP441 Mic inside Head Left Ear (+X) — positioned at X=+36.6 so Drop-In clears curved rear opening!
    mc = cfg["mic_inmp441"]
    mic_d = float(mc["pcb_diameter"])
    mic_t = float(mc["pcb_thickness"])
    mic_plug = float(mc["plug_depth_total"])
    mic_cx_pcb = 36.6
    mic_cy = -7.0
    mic_cz = h_zc  # 175.25

    # Torso coordinates (Sleeker Pear-Tapered 88 -> 74 W x 72 D x 92 H, raised to Z=46..138!)
    t_wb, t_wt = float(tc["width_bottom"]), float(tc["width_top"])
    t_d, t_h = float(tc["depth"]), float(tc["height"])
    t_z0, t_z1 = float(tc["z_min"]), float(tc["z_max"])
    t_y0, t_y1 = -t_d * 0.5, +t_d * 0.5
    t_front_t = 2.0

    # Speaker SUNVOICE 3740 (Centered inside raised Torso -> clears Z0=47.8 & >=29 mm magnet isolation!)
    spc = cfg["speaker_sunvoice_3740"]
    spk_fw, spk_fh, spk_ft = float(spc["flange_w"]), float(spc["flange_h"]), float(spc["flange_thickness"])
    spk_md, spk_d = float(spc["magnet_d"]), float(spc["total_depth"])
    spk_cz = 77.0
    spk_y_front = t_y0 + t_front_t + 1.8  # -32.2 (clears curved front bevel; magnet ends at Y=+1.8)

    # ESP32-S3 (Horizontal Upper Bay: only 1.8 mm behind hatch so split Dual USB-C plugs seat deeply!)
    ec = cfg["esp32_s3"]
    esp_w, esp_h = float(ec["pcb_w"]), float(ec["pcb_h"])
    esp_plug_h = float(ec["height_with_plugs"])  # 19.5
    esp_z_top = 131.0  # PCB Z = 129.0..131.0, Dupont plugs down to Z = 111.5
    esp_y_back = t_y1 - 1.8  # +34.2 -> PCB spans Y = -27.6 .. +34.2

    # MAX98357A Amp (Right-Rear hatch-mounted pocket -X, behind Speaker & above coupler!)
    acfg = cfg["amp_max98357a"]
    amp_w, amp_h, amp_d = float(acfg["pcb_w"]), float(acfg["h_with_pins"]), float(acfg["plug_depth_total"])
    amp_cx = -19.5
    amp_cz = 79.0  # Z = 63.7 .. 94.3 (above coupler Z=56.5, inside hatch!)
    amp_cy = 18.6  # Y = +2.9 .. +34.3 (clears magnet +1.1 mm & stays before hatch 34.6!)

    # 3V3 Hub & GND Hub (Stacked in Isolated Hatch-Mounted +X Pockets)
    hcfg = cfg["power_hubs_6pin"]
    hub_l, hub_w, hub_d = float(hcfg["length"]), float(hcfg["width"]), float(hcfg["height_with_plugs"])
    hub_cx = +19.5
    hub3_cz = 65.5   # Z = 53.6 .. 77.4
    hubg_cz = 95.5   # Z = 83.6 .. 107.4 (6.2 mm+ vertical separation!)
    hub_cy = 24.0    # Y = +14.75 .. +33.25

    return {
        "w": w, "slip": slip, "jclr": jclr,
        "head": {
            "w": h_w, "d": h_d, "h": h_h, "r": float(hc["corner_r"]),
            "cham": float(hc["front_chamfer"]), "z0": h_z0, "z1": h_z1, "zc": h_zc,
            "y0": h_y0, "y1": h_y1, "front_t": h_front_t,
            "visor_w": float(hc["visor_w"]), "visor_h": float(hc["visor_h"]),
            "visor_r": float(hc["visor_r"]), "visor_recess": float(hc["visor_recess"]),
            "ear_prot": float(hc["ear_protrusion"]), "ear_h": float(hc["ear_h"]),
            "ear_d": float(hc["ear_d"]), "ear_hole_r": float(hc["ear_grille_hole_r"]),
        },
        "neck": {
            "w": float(nc["width"]), "d": float(nc["depth"]), "h": float(nc["height"]),
            "z0": float(nc["z_min"]), "z1": float(nc["z_max"]),
            "uch_w": float(nc["rear_uchannel_w"]), "uch_d": float(nc["rear_uchannel_d"]),
        },
        "torso": {
            "wb": t_wb, "wt": t_wt, "d": t_d, "h": t_h, "r": float(tc["corner_r"]),
            "cham": float(tc["front_chamfer"]), "z0": t_z0, "z1": t_z1,
            "y0": t_y0, "y1": t_y1, "front_t": t_front_t,
            "arm_d": float(tc["arm_socket_d"]), "arm_z": float(tc["arm_socket_z"]),
            "duct_d": float(tc["wire_duct_d"]),
        },
        "legs": {
            "w": float(lc["leg_w"]), "d": float(lc["leg_d"]),
            "z0": float(lc["leg_z_min"]), "z1": float(lc["leg_z_max"]),
            "cx": float(lc["leg_center_x"]),
            "axle_d": float(lc["axle_d"]), "bore_d": float(lc["axle_bore_d"]),
            "axle_z": float(lc["axle_z"]),
            "tr_l": float(lc["track_length"]), "tr_w": float(lc["track_width"]),
            "tr_h": float(lc["track_height"]), "tr_in_x": float(lc["track_inner_x"]),
            "n20_w": float(lc["n20_bay_w"]), "n20_h": float(lc["n20_bay_h"]), "n20_len": float(lc["n20_bay_len"]),
        },
        "arms": {
            "hub_d": float(ac["shoulder_hub_d"]),
            "cap_d": float(ac["shoulder_cap_d"]),
            "peg_d": float(ac["peg_d"]), "peg_len": float(ac["peg_len"]),
            "upper_d": float(ac["upper_arm_d"]),
            "fore_d": float(ac["forearm_d"]),
            "claw_h": float(ac["claw_span_h"]),
            "fore_l": float(ac["forearm_len"]),
        },
        "disp": {
            "w": disp_w, "h": disp_h, "t": disp_t, "plug": disp_plug,
            "win_w": disp_win_w, "win_h": disp_win_h,
            "win_cz": disp_win_cz, "pcb_cz": disp_pcb_cz, "y_front": disp_y_front,
        },
        "sw": {
            "bw": sw_bw, "bd": sw_bd, "bh": sw_bh,
            "leg_span": sw_leg_span, "leg_z": sw_leg_z,
            "cy": sw_cy, "bot_z": sw_bot_z, "cz": sw_cz, "act_top_z": sw_act_top_z,
            "cap_top_d": float(sc["cap_top_d"]), "cap_bore_d": float(sc["cap_bore_d"]), "cap_flange_d": float(sc["cap_flange_d"]),
        },
        "mic": {
            "d": mic_d, "t": mic_t, "plug": mic_plug,
            "cx_pcb": mic_cx_pcb, "cy": mic_cy, "cz": mic_cz,
        },
        "spk": {
            "fw": spk_fw, "fh": spk_fh, "ft": spk_ft,
            "md": spk_md, "d": spk_d,
            "cz": spk_cz, "y_front": spk_y_front,
            "hole_r": float(spc["grille_hole_r"]),
            "coupler_l": float(spc["coupler_len"]), "coupler_w": float(spc["coupler_w"]),
            "wire_len": float(spc["wire_len"]),
        },
        "esp": {
            "w": esp_w, "h": esp_h, "plug_h": esp_plug_h,
            "z_top": esp_z_top, "y_back": esp_y_back,
            "usbc_w": float(ec["usbc_port_w"]), "usbc_h": float(ec["usbc_port_h"]),
            "pill_w": float(ec.get("usbc_pill_w", 10.6)), "pill_h": float(ec.get("usbc_pill_h", 5.2)),
            "pill_pitch": float(ec.get("usbc_pitch", 12.7)),
            "slot_w": float(ec["usbc_slot_w"]), "slot_h": float(ec["usbc_slot_h"]),
            "harness_len": float(ec["main_harness_len"]),
        },
        "amp": {"w": amp_w, "h": amp_h, "d": amp_d, "cx": amp_cx, "cy": amp_cy, "cz": amp_cz},
        "hub": {"l": hub_l, "w": hub_w, "d": hub_d, "cx": hub_cx, "cy": hub_cy, "z3": hub3_cz, "zg": hubg_cz},
    }


# ---------------------------------------------------------------------------
# Exact Hardware & Plug Mockup Envelopes (All 8 Boards + Coupler)
# ---------------------------------------------------------------------------

def build_hardware_envelopes(dd: dict) -> dict[str, tuple[Part.Shape, str]]:
    hw = {}

    # 1. Display GMT130 (PCB + Dupont plugs behind PCB)
    d = dd["disp"]
    disp_pcb = make_box_c(0.0, d["y_front"] + d["t"] * 0.5, d["pcb_cz"], d["w"], d["t"], d["h"])
    disp_plug = make_box_c(
        0.0,
        d["y_front"] + d["t"] + (d["plug"] - d["t"]) * 0.5,
        d["pcb_cz"] - d["h"] * 0.5 + 8.0,
        21.0,
        d["plug"] - d["t"],
        12.0,
    )
    hw["HW_Display_GMT130"] = (fuse_all([disp_pcb, disp_plug]), "head")

    # 2. Top 6x6 Switch (Body + Plunger + Twin Legs at X=±3.55 + Wire Drop behind shelf)
    s = dd["sw"]
    sw_body = make_box_c(0.0, s["cy"], s["cz"], s["bw"], s["bd"], s["bh"])
    sw_btn = make_cyl_z(0.0, s["cy"], s["bot_z"] + s["bh"] + 0.8, 1.65, 1.6)
    sw_leg_l = make_box_c(-3.55, s["cy"], s["bot_z"] - s["leg_z"] * 0.5, 1.0, 4.8, s["leg_z"])
    sw_leg_r = make_box_c(+3.55, s["cy"], s["bot_z"] - s["leg_z"] * 0.5, 1.0, 4.8, s["leg_z"])
    hw["HW_Top_Switch"] = (fuse_all([sw_body, sw_btn, sw_leg_l, sw_leg_r]), "head")

    # 3. INMP441 Mic (Round PCB + 6-pin Dupont plugs behind Left +X ear)
    m = dd["mic"]
    mic_pcb = make_cyl_x(m["cx_pcb"], m["cy"], m["cz"], m["d"] * 0.5, m["t"])
    mic_plug = make_cyl_x(m["cx_pcb"] - m["t"] * 0.5 - (m["plug"] - m["t"]) * 0.5, m["cy"], m["cz"], 4.8, m["plug"] - m["t"])
    hw["HW_Mic_INMP441"] = (fuse_all([mic_pcb, mic_plug]), "head")

    # 4. SUNVOICE 3740 Speaker (Square flange + cone + heavy magnet + rear JST coupler)
    k = dd["spk"]
    spk_fl = make_box_c(0.0, k["y_front"] + k["ft"] * 0.5, k["cz"], k["fw"], k["ft"], k["fh"])
    spk_cone = make_cyl_y(0.0, k["y_front"] + k["ft"] + 7.5, k["cz"], 23.0, 15.0)
    spk_mag = make_cyl_y(0.0, k["y_front"] + k["d"] - 8.75, k["cz"], k["md"] * 0.5, 17.5)
    # Speaker rear JST/wire exit (18.4 x 7.0 mm coupler) sits safely in lower-right rear gap above bottom fence & below Amp!
    spk_coupler = make_box_c(-17.5, 4.0, 56.5, k["coupler_w"], k["coupler_l"], 8.0)
    hw["HW_Speaker_SUNVOICE"] = (fuse_all([spk_fl, spk_cone, spk_mag, spk_coupler]), "torso")

    # 5. ESP32-S3 Horizontal Upper Bay (PCB flat Z=124..126, plugs down Z=106.5..124)
    e = dd["esp"]
    esp_pcb = make_box_c(0.0, e["y_back"] - e["h"] * 0.5, e["z_top"] - 1.0, e["w"], e["h"], 2.0)
    esp_plugs = make_box_c(0.0, e["y_back"] - e["h"] * 0.5, e["z_top"] - 2.0 - (e["plug_h"] - 2.0) * 0.5, e["w"] - 1.2, e["h"] - 5.0, e["plug_h"] - 2.0)
    hw["HW_ESP32_S3"] = (fuse_all([esp_pcb, esp_plugs]), "torso")

    # 6. MAX98357A Amp (Right-Rear bay X < 0, clear of Ø45.2 magnet)
    a = dd["amp"]
    amp_box = make_box_c(a["cx"], a["cy"], a["cz"], a["w"], a["d"], a["h"])
    hw["HW_Amp_MAX98357A"] = (amp_box, "torso")

    # 7 & 8. Dual Isolated 6-Pin Hubs (3V3 + GND stacked in Left-Rear bay X > 0)
    hb = dd["hub"]
    hub3 = make_box_c(hb["cx"], hb["cy"], hb["z3"], hb["w"], hb["d"], hb["l"])
    hubg = make_box_c(hb["cx"], hb["cy"], hb["zg"], hb["w"], hb["d"], hb["l"])
    hw["HW_Hub_3V3"] = (hub3, "torso")
    hw["HW_Hub_GND"] = (hubg, "torso")

    return hw


# ---------------------------------------------------------------------------
# Head Subsystem (Shell, Back Lid, Top Button, Black Pill Visor, Teal Ear Caps)
# ---------------------------------------------------------------------------

def build_head_assembly(dd: dict) -> tuple[Part.Shape, Part.Shape, Part.Shape, Part.Shape, Part.Shape]:
    hd = dd["head"]
    w = dd["w"]
    slip = dd["slip"]
    jclr = dd["jclr"]

    # 1. Outer Head body (96 x 50 x 64 mm, R=20, 3-step <=39-deg pillowed front & 3.8 mm rear curve!)
    cham_back = 3.8
    head_outer = make_chamfered_box_y(0.0, 0.0, hd["zc"], hd["w"], hd["d"], hd["h"], hd["r"], hd["cham"], cham_back)

    # Inner Head Cavity matching curved back cleanly (opens at +Y to 84.8 x 52.8 mm with 0 overhangs!)
    cav_w = hd["w"] - 3.0  # 93.0 (1.5 mm side walls)
    cav_h = hd["h"] - 3.6  # 60.4 (keeps top_catch_l/r Head_Lid lock = 2.35 mm^3)
    cav_r = max(4.0, hd["r"] - 1.8)
    cav_y0 = hd["y0"] + hd["front_t"]
    head_cav = make_chamfered_box_y(0.0, 0.5 * (cav_y0 + hd["y1"]), hd["zc"], cav_w, hd["y1"] - cav_y0, cav_h, cav_r, max(2.0, hd["cham"] - 2.4), cham_back)
    # Trim rear step clean past hd["y1"] so cavity exits crisp at Y=+25.0 (unchanged lid seat)
    rear_exit_w = (hd["w"] - 3.6) - 2.0 * cham_back
    rear_exit_h = cav_h - 2.0 * cham_back
    rear_exit_r = max(4.0, cav_r - cham_back)
    head_rear_exit = make_round_prism_y(0.0, hd["y1"] + 2.0, hd["zc"], rear_exit_w, 6.0, rear_exit_h, rear_exit_r)
    head_cav = head_cav.fuse(head_rear_exit)

    # Front Visor Locating Holes + 0.28 mm Visor Groove + TRUE 1:1 SQUARE Window (Y-axis holes -> 0 overhangs!)
    d = dd["disp"]
    visor_outer_cut = make_round_prism_y(0.0, hd["y0"] + 0.02, d["win_cz"], hd["visor_w"], 0.56, hd["visor_h"], hd["visor_r"])
    visor_inner_keep = make_round_prism_y(0.0, hd["y0"] + 0.02, d["win_cz"], hd["visor_w"] - 1.4, 0.9, hd["visor_h"] - 1.4, max(2.0, hd["visor_r"] - 0.7))
    visor_cut = visor_outer_cut.cut(visor_inner_keep)
    win_cut = make_round_prism_y(0.0, hd["y0"] + hd["front_t"] * 0.5, d["win_cz"], d["win_w"], hd["front_t"] + 2.0, d["win_h"], 1.5)
    visor_pin_holes = [
        make_cyl_y(-21.0, hd["y0"] + hd["front_t"] * 0.5, d["win_cz"], 1.32, hd["front_t"] + 2.0),
        make_cyl_y(+21.0, hd["y0"] + hd["front_t"] * 0.5, d["win_cz"], 1.32, hd["front_t"] + 2.0),
    ]

    # Top Button Teardrop Bore (axis Z, 42-deg peak along +Y for 0-support printing)
    s = dd["sw"]
    btn_bore = make_teardrop_z(0.0, s["cy"], hd["z1"] - w * 0.5, s["cap_bore_d"] * 0.5, w + 4.0, apex_dir_y=1.0)

    # Bottom Neck Recess (1.1 mm key), Wire Slot & Twin Cantilever Snap-Clip Pass Slots
    nk = dd["neck"]
    neck_in_cut = make_pointed_slot_z(0.0, -4.5, hd["z0"] + w * 0.5, nk["uch_w"], 11.0, w + 4.0)
    neck_key_cut = make_round_prism_z(0.0, 0.0, hd["z0"] + 0.55, nk["w"] + 0.4, nk["d"] + 0.4, 1.3, 4.8)
    neck_clip_slots = [
        make_box_c(-11.45, -7.9, hd["z0"] + 1.4, 2.3, 10.6, 3.4),
        make_box_c(+11.45, -7.9, hd["z0"] + 1.4, 2.3, 10.6, 3.4),
    ]

    # 7-Hole Perforated Acoustic Grilles + Twin Ear-Cap Pin Bores on BOTH Side Walls (41-deg teardrops -> 0 overhangs!)
    mic_holes = []
    ear_pin_holes = []
    m = dd["mic"]
    for side in (-1.0, 1.0):
        hx_cx = side * (hd["w"] * 0.5 - w * 0.5)
        hx_len = w + 5.0
        mic_holes.append(make_teardrop_x(hx_cx, m["cy"], m["cz"], hd["ear_hole_r"], hx_len, apex_dir_y=1.0))
        for k in range(6):
            ang = k * math.pi / 3.0
            mic_holes.append(make_teardrop_x(
                hx_cx,
                m["cy"] + 3.2 * math.cos(ang),
                m["cz"] + 3.2 * math.sin(ang),
                hd["ear_hole_r"],
                hx_len,
                apex_dir_y=1.0,
            ))
        ear_pin_holes.append(make_teardrop_x(hx_cx, m["cy"], m["cz"] - 8.2, 1.32, hx_len, apex_dir_y=1.0))
        ear_pin_holes.append(make_teardrop_x(hx_cx, m["cy"], m["cz"] + 8.2, 1.32, hx_len, apex_dir_y=1.0))

    # Rear Lid Seat & Hidden Inner Snap Pockets (NO visible top slits on outside!)
    lid_w = rear_exit_w - 2.0 * jclr
    lid_h = rear_exit_h - 2.0 * jclr
    lid_r = rear_exit_r - jclr
    lid_zc = hd["zc"]
    lid_y0 = hd["y1"] - 1.4  # +23.6
    bot_pocket_l = make_box_c(-16.0, lid_y0 + 0.5, lid_zc - lid_h * 0.5 - 0.8, 10.6, 1.8, 1.8)
    bot_pocket_r = make_box_c(+16.0, lid_y0 + 0.5, lid_zc - lid_h * 0.5 - 0.8, 10.6, 1.8, 1.8)
    # Hidden side-inner snap pockets centered at X=±18.5 (clear of Display ±13.3!)
    top_catch_l = make_box_c(-18.5, lid_y0 - 0.6, lid_zc + lid_h * 0.5 + 0.7, 8.6, 2.0, 1.5)
    top_catch_r = make_box_c(+18.5, lid_y0 - 0.6, lid_zc + lid_h * 0.5 + 0.7, 8.6, 2.0, 1.5)
    pull_notch = make_box_c(0.0, hd["y1"] - 0.3, lid_zc + lid_h * 0.5 + 0.4, 12.0, 1.8, 1.8)

    head_shell = cut_all(
        head_outer,
        [head_cav, visor_cut, win_cut, btn_bore, neck_in_cut, neck_key_cut, bot_pocket_l, bot_pocket_r, top_catch_l, top_catch_r, pull_notch]
        + neck_clip_slots
        + visor_pin_holes + mic_holes + ear_pin_holes,
    )

    # Internal Vertical Cradles & Wire Guides (ALL anchored directly into inner walls -> 1 solid & 0 overhangs!)
    cradle_y0 = cav_y0 - 0.3
    disp_rail_y1 = cav_y0 + 4.8
    disp_rail_l = make_box_c(-(d["w"] * 0.5 + slip * 0.5 + 1.0), 0.5 * (cradle_y0 + disp_rail_y1), d["pcb_cz"], 2.0, disp_rail_y1 - cradle_y0, d["h"] + 1.0)
    disp_rail_r = make_box_c(+(d["w"] * 0.5 + slip * 0.5 + 1.0), 0.5 * (cradle_y0 + disp_rail_y1), d["pcb_cz"], 2.0, disp_rail_y1 - cradle_y0, d["h"] + 1.0)
    disp_bot_l = make_box_c(-9.0, 0.5 * (cradle_y0 + disp_rail_y1), d["pcb_cz"] - d["h"] * 0.5 - slip * 0.5 - 1.0, 8.0, disp_rail_y1 - cradle_y0, 2.0)
    disp_bot_r = make_box_c(+9.0, 0.5 * (cradle_y0 + disp_rail_y1), d["pcb_cz"] - d["h"] * 0.5 - slip * 0.5 - 1.0, 8.0, disp_rail_y1 - cradle_y0, 2.0)

    # Top 6x6 Tactile Switch Horizontal Shelf (stout 3.0 mm walls clearing Top_Button_Cap!)
    sw_shelf_y0 = cradle_y0
    sw_shelf_y1 = s["cy"] + 3.8
    sw_top_lim = hd["z1"] - 5.2
    sw_shelf = make_box_c(0.0, 0.5 * (sw_shelf_y0 + sw_shelf_y1), s["bot_z"] - 1.2, 5.2, sw_shelf_y1 - sw_shelf_y0, 2.0)
    sw_side_l = make_box_c(-6.2, 0.5 * (sw_shelf_y0 + sw_shelf_y1), 0.5 * (s["bot_z"] - 2.2 + sw_top_lim), 3.0, sw_shelf_y1 - sw_shelf_y0, sw_top_lim - (s["bot_z"] - 2.2))
    sw_side_r = make_box_c(+6.2, 0.5 * (sw_shelf_y0 + sw_shelf_y1), 0.5 * (s["bot_z"] - 2.2 + sw_top_lim), 3.0, sw_shelf_y1 - sw_shelf_y0, sw_top_lim - (s["bot_z"] - 2.2))
    sw_bridge_l = make_box_c(-3.6, 0.5 * (sw_shelf_y0 + sw_shelf_y0 + 5.2), s["bot_z"] - 1.2, 2.2, 5.2, 2.0)
    sw_bridge_r = make_box_c(+3.6, 0.5 * (sw_shelf_y0 + sw_shelf_y0 + 5.2), s["bot_z"] - 1.2, 2.2, 5.2, 2.0)

    # INMP441 Mic Cradle on Left Ear (+X) (anchored cleanly down into front inner wall cradle_y0 -> 0 overhangs!)
    mic_y0 = cradle_y0
    mic_y1 = m["cy"] + m["d"] * 0.5 - 1.5
    mic_x_fuse = hd["w"] * 0.5 - 0.6
    mic_top = make_box_c(0.5 * (m["cx_pcb"] - 2.0 + mic_x_fuse), 0.5 * (mic_y0 + mic_y1), m["cz"] + m["d"] * 0.5 + slip * 0.5 + 1.0, mic_x_fuse - (m["cx_pcb"] - 2.0), mic_y1 - mic_y0, 2.0)
    mic_bot = make_box_c(0.5 * (m["cx_pcb"] - 2.0 + mic_x_fuse), 0.5 * (mic_y0 + mic_y1), m["cz"] - m["d"] * 0.5 - slip * 0.5 - 1.0, mic_x_fuse - (m["cx_pcb"] - 2.0), mic_y1 - mic_y0, 2.0)

    # Two Head Wire-Mesh Retaining Posts & Internal Neck Clip Catch Ledges (anchored into front inner wall!)
    wire_post_l = make_round_prism_y(-11.0, 0.5 * (cradle_y0 + cav_y0 + 10.0), 149.2, 2.4, (cav_y0 + 10.0) - cradle_y0, 4.2, 1.0)
    wire_post_r = make_round_prism_y(+11.0, 0.5 * (cradle_y0 + cav_y0 + 10.0), 149.2, 2.4, (cav_y0 + 10.0) - cradle_y0, 4.2, 1.0)
    head_neck_catch_l = make_box_c(-14.2, 0.5 * (cradle_y0 + (-2.0)), hd["z0"] + 1.7, 3.4, (-2.0) - cradle_y0, 1.6)
    head_neck_catch_r = make_box_c(+14.2, 0.5 * (cradle_y0 + (-2.0)), hd["z0"] + 1.7, 3.4, (-2.0) - cradle_y0, 1.6)
    head_neck_pad = make_box_c(0.0, 0.5 * (cradle_y0 + 2.5), hd["z0"] + 2.95, 20.4, 2.5 - cradle_y0, 3.5)

    head_shell = fuse_all([
        head_shell,
        disp_rail_l, disp_rail_r, disp_bot_l, disp_bot_r,
        sw_shelf, sw_side_l, sw_side_r, sw_bridge_l, sw_bridge_r,
        mic_top, mic_bot,
        wire_post_l, wire_post_r,
        head_neck_catch_l, head_neck_catch_r, head_neck_pad,
    ])
    head_shell = head_shell.common(make_chamfered_box_y(0.0, 0.0, hd["zc"], hd["w"] - 0.1, hd["d"], hd["h"], hd["r"], hd["cham"], cham_back))
    head_shell = cut_all(head_shell, [btn_bore, neck_in_cut, neck_key_cut] + neck_clip_slots + mic_holes + ear_pin_holes)

    # 2. Clean Flat-Printing Head Back Lid (11.5 mm low-strain XY flex latches at X=±18.5!)
    lid_plate = make_chamfered_box_y(0.0, 0.5 * (lid_y0 + hd["y1"]), lid_zc, lid_w, hd["y1"] - lid_y0, lid_h, lid_r, 0.0, 0.3)
    lt_l = make_box_c(-16.0, lid_y0 + 0.7, lid_zc - lid_h * 0.5 - 0.5, 9.6, 1.4, 1.3)
    lt_r = make_box_c(+16.0, lid_y0 + 0.7, lid_zc - lid_h * 0.5 - 0.5, 9.6, 1.4, 1.3)
    # 11.5 mm low-strain spring-cantilever arms anchored to +Y plate + catching hooks
    lsnap_arm_l = make_box_c(-18.5, lid_y0 - 0.4, lid_zc + lid_h * 0.5 - 5.2, 7.6, 1.2, 11.5)
    lsnap_arm_r = make_box_c(+18.5, lid_y0 - 0.4, lid_zc + lid_h * 0.5 - 5.2, 7.6, 1.2, 11.5)
    lsnap_l = make_box_c(-18.5, lid_y0 - 0.4, lid_zc + lid_h * 0.5 + 0.45, 7.6, 1.2, 0.9)
    lsnap_r = make_box_c(+18.5, lid_y0 - 0.4, lid_zc + lid_h * 0.5 + 0.45, 7.6, 1.2, 0.9)

    disp_rear_pad = make_box_c(0.0, 0.5 * (lid_y0 + (d["y_front"] + d["plug"] + 1.0)), d["pcb_cz"] + 10.0, 7.6, lid_y0 - (d["y_front"] + d["plug"] + 1.0) + 0.5, 4.8)
    mic_rear_pad = make_box_c(m["cx_pcb"] - m["plug"] - 2.2, 0.5 * (lid_y0 + m["cy"]), m["cz"], 4.6, lid_y0 - m["cy"] + 1.0, 5.5)
    head_back_lid = fuse_all([lid_plate, lt_l, lt_r, lsnap_arm_l, lsnap_arm_r, lsnap_l, lsnap_r, disp_rear_pad, mic_rear_pad])

    # 3. Low-Profile Coral Top Button Cap (parameterized from hd["z1"] -> 0 overhangs upside-down!)
    cap_top = make_cyl_z(0.0, s["cy"], hd["z1"] + 0.6, s["cap_top_d"] * 0.5, 3.0)
    cap_stem = make_cyl_z(0.0, s["cy"], hd["z1"] - 1.5, 7.2, 3.0)
    cap_cone = Part.makeCone(s["cap_flange_d"] * 0.5 - 0.3, 7.2, 2.4, App.Vector(0.0, s["cy"], hd["z1"] - 4.8), App.Vector(0, 0, 1))
    cap_plunger = make_cyl_z(0.0, s["cy"], s["act_top_z"] + 1.3, 2.4, 2.4)
    top_button_cap = fuse_all([cap_top, cap_stem, cap_cone, cap_plunger])

    # 4. Separate Flat-Printing Black Pill Visor Bezel (0.0 mm bed chamfer -> clean matte PEI face, pins point straight UP!)
    bez_body = make_chamfered_box_y(0.0, hd["y0"] - 0.6, d["win_cz"], hd["visor_w"], 1.2, hd["visor_h"], hd["visor_r"], 0.0, 0.0)
    bez_win = make_round_prism_y(0.0, hd["y0"] - 0.6, d["win_cz"], d["win_w"], 4.0, d["win_h"], 1.5)
    bez_pin_l = make_cyl_y(-21.0, hd["y0"] + 0.9, d["win_cz"], 1.20, 1.8)
    bez_pin_r = make_cyl_y(+21.0, hd["y0"] + 0.9, d["win_cz"], 1.20, 1.8)
    visor_bezel = fuse_all([bez_body.cut(bez_win), bez_pin_l, bez_pin_r])

    # 5. Separate Flat-Printing Teal 7-Hole Perforated Ear Caps (22 x 16 x 4.5 mm on |X|=48.0..52.5!)
    ears_list = []
    for side in (-1.0, 1.0):
        ex0 = side * (hd["w"] * 0.5)
        ex_mid = side * (hd["w"] * 0.5 + hd["ear_prot"] * 0.5)
        def _ewire(x_val: float, w_y: float, h_z: float, rad: float) -> Part.Wire:
            hy, hz = w_y * 0.5, h_z * 0.5
            r_e = min(rad, hy - 0.1, hz - 0.1)
            pts_e = [
                App.Vector(x_val, m["cy"] - hy + r_e, m["cz"] - hz),
                App.Vector(x_val, m["cy"] + hy - r_e, m["cz"] - hz),
                App.Vector(x_val, m["cy"] + hy, m["cz"] - hz + r_e),
                App.Vector(x_val, m["cy"] + hy, m["cz"] + hz - r_e),
                App.Vector(x_val, m["cy"] + hy - r_e, m["cz"] + hz),
                App.Vector(x_val, m["cy"] - hy + r_e, m["cz"] + hz),
                App.Vector(x_val, m["cy"] - hy, m["cz"] + hz - r_e),
                App.Vector(x_val, m["cy"] - hy, m["cz"] - hz + r_e),
            ]
            arcs_e = [
                App.Vector(x_val, m["cy"] + hy - r_e + r_e * math.cos(-math.pi / 4), m["cz"] - hz + r_e + r_e * math.sin(-math.pi / 4)),
                App.Vector(x_val, m["cy"] + hy - r_e + r_e * math.cos(math.pi / 4), m["cz"] + hz - r_e + r_e * math.sin(math.pi / 4)),
                App.Vector(x_val, m["cy"] - hy + r_e + r_e * math.cos(3 * math.pi / 4), m["cz"] + hz - r_e + r_e * math.sin(3 * math.pi / 4)),
                App.Vector(x_val, m["cy"] - hy + r_e + r_e * math.cos(5 * math.pi / 4), m["cz"] - hz + r_e + r_e * math.sin(5 * math.pi / 4)),
            ]
            return Part.Wire([
                Part.makeLine(pts_e[0], pts_e[1]), Part.Arc(pts_e[1], arcs_e[0], pts_e[2]).toShape(),
                Part.makeLine(pts_e[2], pts_e[3]), Part.Arc(pts_e[3], arcs_e[1], pts_e[4]).toShape(),
                Part.makeLine(pts_e[4], pts_e[5]), Part.Arc(pts_e[5], arcs_e[2], pts_e[6]).toShape(),
                Part.makeLine(pts_e[6], pts_e[7]), Part.Arc(pts_e[7], arcs_e[3], pts_e[0]).toShape(),
            ])
        ear_body = Part.Face(_ewire(ex0, hd["ear_d"], hd["ear_h"], 5.5)).extrude(App.Vector(side * (hd["ear_prot"] - 0.6), 0.0, 0.0))
        epin_1 = make_cyl_x(ex0 - side * 1.1, m["cy"], m["cz"] - 8.2, 1.20, 2.2)
        epin_2 = make_cyl_x(ex0 - side * 1.1, m["cy"], m["cz"] + 8.2, 1.20, 2.2)
        ear_cuts = [make_cyl_x(ex_mid, m["cy"], m["cz"], hd["ear_hole_r"], hd["ear_prot"] + 4.0)]
        for k in range(6):
            ang = k * math.pi / 3.0
            ear_cuts.append(make_cyl_x(
                ex_mid, m["cy"] + 3.2 * math.cos(ang), m["cz"] + 3.2 * math.sin(ang), hd["ear_hole_r"], hd["ear_prot"] + 4.0
            ))
        ears_list.append(cut_all(fuse_all([ear_body, epin_1, epin_2]), ear_cuts))
    ear_caps_lr = fuse_all(ears_list)

    return head_shell, head_back_lid, top_button_cap, visor_bezel, ear_caps_lr


# ---------------------------------------------------------------------------
# Compact Neck Collar (XY-Plane Tool-Free Snap Clips + 18 mm Open U-Channel!)
# ---------------------------------------------------------------------------

def build_neck_collar(dd: dict) -> Part.Shape:
    nk = dd["neck"]
    zc = 0.5 * (nk["z0"] + nk["z1"])  # 140.75
    outer = make_round_prism_z(0.0, 0.0, zc, nk["w"], nk["d"], nk["h"] + 1.8, 4.6)
    uch_cut = make_box_c(0.0, 6.0, zc, nk["uch_w"], 28.0, nk["h"] + 6.0)
    def _wxy(z_val: float, sx: float, sy: float, r: float) -> Part.Wire:
        hx, hy = sx * 0.5, sy * 0.5
        r = min(float(r), hx - 0.05, hy - 0.05)
        pts = [
            App.Vector(-hx + r, -hy, z_val), App.Vector(+hx - r, -hy, z_val),
            App.Vector(+hx, -hy + r, z_val), App.Vector(+hx, +hy - r, z_val),
            App.Vector(+hx - r, +hy, z_val), App.Vector(-hx + r, +hy, z_val),
            App.Vector(-hx, +hy - r, z_val), App.Vector(-hx, -hy + r, z_val),
        ]
        c_arcs = [
            App.Vector(+hx - r + r * math.cos(-math.pi / 4), -hy + r + r * math.sin(-math.pi / 4), z_val),
            App.Vector(+hx - r + r * math.cos(math.pi / 4), +hy - r + r * math.sin(math.pi / 4), z_val),
            App.Vector(-hx + r + r * math.cos(3 * math.pi / 4), +hy - r + r * math.sin(3 * math.pi / 4), z_val),
            App.Vector(-hx + r + r * math.cos(5 * math.pi / 4), -hy + r + r * math.sin(5 * math.pi / 4), z_val),
        ]
        return Part.Wire([
            Part.makeLine(pts[0], pts[1]), Part.Arc(pts[1], c_arcs[0], pts[2]).toShape(),
            Part.makeLine(pts[2], pts[3]), Part.Arc(pts[3], c_arcs[1], pts[4]).toShape(),
            Part.makeLine(pts[4], pts[5]), Part.Arc(pts[5], c_arcs[2], pts[6]).toShape(),
            Part.makeLine(pts[6], pts[7]), Part.Arc(pts[7], c_arcs[3], pts[0]).toShape(),
        ])
    dz_in = max(0.8, nk["h"] * 0.5 - 1.55)
    waist_ring_outer = make_round_prism_z(0.0, 0.0, zc, nk["w"] + 4.0, nk["d"] + 4.0, nk["h"] - 1.2, 5.2)
    # Keep flat -Y front landing strip unbroken for >=130 mm2 PEI bed adhesion + zero front waist overhang
    waist_front_keep = make_box_c(0.0, -nk["d"] * 0.5, zc, 19.0, 2.8, nk["h"] + 4.0)
    waist_core = Part.makeLoft([
        _wxy(zc - nk["h"] * 0.5 + 0.6, nk["w"] + 0.4, nk["d"] + 0.4, 4.6),
        _wxy(zc - dz_in, nk["w"] - 1.6, nk["d"] - 1.6, 3.8),
        _wxy(zc + dz_in, nk["w"] - 1.6, nk["d"] - 1.6, 3.8),
        _wxy(zc + nk["h"] * 0.5 - 0.6, nk["w"] + 0.4, nk["d"] + 0.4, 4.6),
    ], True, True)
    waist_cut = waist_ring_outer.cut(waist_core).cut(waist_front_keep)
    collar = cut_all(outer, [uch_cut, waist_cut])

    # 4 Low-Strain XY-Plane Snap Arms (print flat front-down -> 0 overhangs & 3x stronger flex!)
    snap_add = []
    snap_cuts = []
    y_front_collar = -nk["d"] * 0.5  # -13.0 (bed face)
    for side in (-1.0, 1.0):
        # Relief slot with <=33-deg self-supporting V-gable roof at Y=-2.7 (0 ceiling overhangs!)
        snap_cuts.append(make_box_c(side * 10.0, -5.8, zc, 1.3, 6.2, nk["h"] + 3.2))
        s_peak = Part.Face(Part.Wire([
            Part.makeLine(App.Vector(side * 9.35, -2.7, zc - 4.6), App.Vector(side * 10.65, -2.7, zc - 4.6)),
            Part.makeLine(App.Vector(side * 10.65, -2.7, zc - 4.6), App.Vector(side * 10.0, -1.6, zc - 4.6)),
            Part.makeLine(App.Vector(side * 10.0, -1.6, zc - 4.6), App.Vector(side * 9.35, -2.7, zc - 4.6)),
        ])).extrude(App.Vector(0.0, 0.0, nk["h"] + 3.2))
        snap_cuts.append(s_peak)

        # Upper Arm + Outward Catch Hook (Z = 146.15..148.0) with 42-deg XY lead-in from Y=-8.6 -> Y=-6.6
        u_arm = make_box_c(side * 11.2, -5.8, nk["z1"] + 0.6, 1.3, 5.6, 8.0)
        u_hook = Part.Face(Part.Wire([
            Part.makeLine(App.Vector(side * 11.85, -8.6, 146.15), App.Vector(side * 13.7, -6.6, 146.15)),
            Part.makeLine(App.Vector(side * 13.7, -6.6, 146.15), App.Vector(side * 13.7, -3.0, 146.15)),
            Part.makeLine(App.Vector(side * 13.7, -3.0, 146.15), App.Vector(side * 11.85, -3.0, 146.15)),
            Part.makeLine(App.Vector(side * 11.85, -3.0, 146.15), App.Vector(side * 11.85, -8.6, 146.15)),
        ])).extrude(App.Vector(0.0, 0.0, 1.8))
        u_cham = Part.makeLoft([
            Part.Wire([
                Part.makeLine(App.Vector(side * 10.55, -8.6, 147.95), App.Vector(side * 11.85, -8.6, 147.95)),
                Part.makeLine(App.Vector(side * 11.85, -8.6, 147.95), App.Vector(side * 13.7, -6.6, 147.95)),
                Part.makeLine(App.Vector(side * 13.7, -6.6, 147.95), App.Vector(side * 13.7, -3.0, 147.95)),
                Part.makeLine(App.Vector(side * 13.7, -3.0, 147.95), App.Vector(side * 10.55, -3.0, 147.95)),
                Part.makeLine(App.Vector(side * 10.55, -3.0, 147.95), App.Vector(side * 10.55, -8.6, 147.95)),
            ]),
            Part.Wire([
                Part.makeLine(App.Vector(side * 10.55, -8.6, 148.7), App.Vector(side * 11.85, -8.6, 148.7)),
                Part.makeLine(App.Vector(side * 11.85, -8.6, 148.7), App.Vector(side * 11.85, -6.6, 148.7)),
                Part.makeLine(App.Vector(side * 11.85, -6.6, 148.7), App.Vector(side * 11.85, -3.0, 148.7)),
                Part.makeLine(App.Vector(side * 11.85, -3.0, 148.7), App.Vector(side * 10.55, -3.0, 148.7)),
                Part.makeLine(App.Vector(side * 10.55, -3.0, 148.7), App.Vector(side * 10.55, -8.6, 148.7)),
            ]),
        ], True, True)
        u_ramp = Part.makeLoft([
            Part.Wire([
                Part.makeLine(App.Vector(side * 10.55, y_front_collar, nk["z1"] + 0.8), App.Vector(side * 11.85, y_front_collar, nk["z1"] + 0.8)),
                Part.makeLine(App.Vector(side * 11.85, y_front_collar, nk["z1"] + 0.8), App.Vector(side * 11.85, y_front_collar, nk["z1"] + 1.4)),
                Part.makeLine(App.Vector(side * 11.85, y_front_collar, nk["z1"] + 1.4), App.Vector(side * 10.55, y_front_collar, nk["z1"] + 1.4)),
                Part.makeLine(App.Vector(side * 10.55, y_front_collar, nk["z1"] + 1.4), App.Vector(side * 10.55, y_front_collar, nk["z1"] + 0.8)),
            ]),
            Part.Wire([
                Part.makeLine(App.Vector(side * 10.55, -8.6, nk["z1"] + 0.8), App.Vector(side * 11.85, -8.6, nk["z1"] + 0.8)),
                Part.makeLine(App.Vector(side * 11.85, -8.6, nk["z1"] + 0.8), App.Vector(side * 11.85, -8.6, 148.0)),
                Part.makeLine(App.Vector(side * 11.85, -8.6, 148.0), App.Vector(side * 10.55, -8.6, 148.0)),
                Part.makeLine(App.Vector(side * 10.55, -8.6, 148.0), App.Vector(side * 10.55, -8.6, nk["z1"] + 0.8)),
            ]),
        ], True, True)

        # Lower Arm + Outward Catch Hook (Z = 133.55..135.35)
        l_arm = make_box_c(side * 11.2, -5.8, nk["z0"] - 0.6, 1.3, 5.6, 8.0)
        l_hook = Part.Face(Part.Wire([
            Part.makeLine(App.Vector(side * 11.85, -8.6, 133.55), App.Vector(side * 13.7, -6.6, 133.55)),
            Part.makeLine(App.Vector(side * 13.7, -6.6, 133.55), App.Vector(side * 13.7, -3.0, 133.55)),
            Part.makeLine(App.Vector(side * 13.7, -3.0, 133.55), App.Vector(side * 11.85, -3.0, 133.55)),
            Part.makeLine(App.Vector(side * 11.85, -3.0, 133.55), App.Vector(side * 11.85, -8.6, 133.55)),
        ])).extrude(App.Vector(0.0, 0.0, 1.8))
        l_cham = Part.makeLoft([
            Part.Wire([
                Part.makeLine(App.Vector(side * 10.55, -8.6, 133.55), App.Vector(side * 11.85, -8.6, 133.55)),
                Part.makeLine(App.Vector(side * 11.85, -8.6, 133.55), App.Vector(side * 13.7, -6.6, 133.55)),
                Part.makeLine(App.Vector(side * 13.7, -6.6, 133.55), App.Vector(side * 13.7, -3.0, 133.55)),
                Part.makeLine(App.Vector(side * 13.7, -3.0, 133.55), App.Vector(side * 10.55, -3.0, 133.55)),
                Part.makeLine(App.Vector(side * 10.55, -3.0, 133.55), App.Vector(side * 10.55, -8.6, 133.55)),
            ]),
            Part.Wire([
                Part.makeLine(App.Vector(side * 10.55, -8.6, 132.8), App.Vector(side * 11.85, -8.6, 132.8)),
                Part.makeLine(App.Vector(side * 11.85, -8.6, 132.8), App.Vector(side * 11.85, -6.6, 132.8)),
                Part.makeLine(App.Vector(side * 11.85, -6.6, 132.8), App.Vector(side * 11.85, -3.0, 132.8)),
                Part.makeLine(App.Vector(side * 11.85, -3.0, 132.8), App.Vector(side * 10.55, -3.0, 132.8)),
                Part.makeLine(App.Vector(side * 10.55, -3.0, 132.8), App.Vector(side * 10.55, -8.6, 132.8)),
            ]),
        ], True, True)
        l_ramp = Part.makeLoft([
            Part.Wire([
                Part.makeLine(App.Vector(side * 10.55, y_front_collar, nk["z0"] - 1.4), App.Vector(side * 11.85, y_front_collar, nk["z0"] - 1.4)),
                Part.makeLine(App.Vector(side * 11.85, y_front_collar, nk["z0"] - 1.4), App.Vector(side * 11.85, y_front_collar, nk["z0"] - 0.8)),
                Part.makeLine(App.Vector(side * 11.85, y_front_collar, nk["z0"] - 0.8), App.Vector(side * 10.55, y_front_collar, nk["z0"] - 0.8)),
                Part.makeLine(App.Vector(side * 10.55, y_front_collar, nk["z0"] - 0.8), App.Vector(side * 10.55, y_front_collar, nk["z0"] - 1.4)),
            ]),
            Part.Wire([
                Part.makeLine(App.Vector(side * 10.55, -8.6, 133.5), App.Vector(side * 11.85, -8.6, 133.5)),
                Part.makeLine(App.Vector(side * 11.85, -8.6, 133.5), App.Vector(side * 11.85, -8.6, nk["z0"] - 0.8)),
                Part.makeLine(App.Vector(side * 11.85, -8.6, nk["z0"] - 0.8), App.Vector(side * 10.55, -8.6, nk["z0"] - 0.8)),
                Part.makeLine(App.Vector(side * 10.55, -8.6, nk["z0"] - 0.8), App.Vector(side * 10.55, -8.6, 133.5)),
            ]),
        ], True, True)

        snap_add.extend([u_arm, u_hook, u_cham, u_ramp, l_arm, l_hook, l_cham, l_ramp])

    return cut_all(fuse_all([collar] + snap_add), snap_cuts)


# ---------------------------------------------------------------------------
# Torso Body + Back Hatch (Isolated 3V3 & GND Hub Cradles + Wire Mesh Bay)
# ---------------------------------------------------------------------------

def build_torso_assembly(dd: dict) -> tuple[Part.Shape, Part.Shape]:
    tr = dd["torso"]
    w = dd["w"]
    slip = dd["slip"]
    jclr = dd["jclr"]
    nk = dd["neck"]

    # 1. Outer Torso Pear-Tapered Pillowed Shell (94->78 W x 72 D x 98.5 H, 3-step <=39-deg curves!)
    cham_front_out = 5.0
    cham_back = 3.8
    torso_outer = make_chamfered_trapezoid_y(tr["y0"], tr["y1"], tr["wb"], tr["wt"], tr["z0"], tr["z1"], tr["r"], cham_front_out, cham_back)

    # Inner Torso Cavity matching curved rear cleanly (0 overhangs, full hand-assembly rear bay!)
    cav_y0 = tr["y0"] + tr["front_t"]  # -34.0
    wb_cav = tr["wb"] - 3.1  # 84.9 (1.55 mm side wall)
    wt_cav = tr["wt"] - 3.1  # 70.9 (1.55 mm side wall)
    z0_cav = tr["z0"] + 1.6  # 47.6
    z1_cav = tr["z1"] - 1.8  # 136.2
    r_cav = max(4.0, tr["r"] - 1.6)
    cham_cav_back = 2.2
    torso_cav = make_chamfered_trapezoid_y(cav_y0, tr["y1"], wb_cav, wt_cav, z0_cav, z1_cav, r_cav, 1.6, cham_cav_back)

    rear_wb = (tr["wb"] - 3.6) - 2.0 * cham_cav_back
    rear_wt = (tr["wt"] - 3.6) - 2.0 * cham_cav_back
    rear_z0 = z0_cav + cham_cav_back        # 49.8 < 50.6 Speaker flange ZMin
    rear_z1 = z1_cav - cham_cav_back        # 134.0 > 131.0 ESP32 ZMax
    rear_r = max(4.0, (tr["r"] - 1.8) - cham_cav_back)
    torso_rear_exit = make_chamfered_trapezoid_y(tr["y1"] - 0.5, tr["y1"] + 6.0, rear_wb, rear_wt, rear_z0, rear_z1, rear_r, 0.0, 0.0)
    torso_cav = torso_cav.fuse(torso_rear_exit)

    # Chest Speaker Grille (44 x 40 mm recessed perimeter score + crisp 7x7 dot matrix -> 0 overhangs!)
    k = dd["spk"]
    front_cuts = []
    gr_out = make_round_prism_y(0.0, tr["y0"] + 0.02, k["cz"], 44.0, 0.56, 40.0, 7.0)
    gr_in = make_round_prism_y(0.0, tr["y0"] + 0.02, k["cz"], 42.6, 0.9, 38.6, 6.3)
    front_cuts.append(gr_out.cut(gr_in))
    for ix in range(-3, 4):
        for iz in range(-3, 4):
            if abs(ix) == 3 and abs(iz) == 3:
                continue
            front_cuts.append(make_cyl_y(ix * 5.2, tr["y0"] + tr["front_t"] * 0.5, k["cz"] + iz * 5.2, k["hole_r"], tr["front_t"] + 3.0))

    # Upper-Chest Teal Dot + Pill Status Bar Groove (0.28 mm shallow score -> 0 overhangs!)
    dot_o = make_cyl_y(-7.0, tr["y0"] + 0.02, 104.5, 2.0, 0.56)
    dot_i = make_cyl_y(-7.0, tr["y0"] + 0.02, 104.5, 1.35, 0.9)
    pill_o = make_round_prism_y(+4.5, tr["y0"] + 0.02, 104.5, 14.0, 0.56, 3.2, 1.4)
    pill_i = make_round_prism_y(+4.5, tr["y0"] + 0.02, 104.5, 12.7, 0.9, 1.9, 0.8)
    front_cuts.extend([dot_o.cut(dot_i), pill_o.cut(pill_i)])

    # Top Neck Wire Opening (18 mm wide), 1.1 mm Key, & Twin Snap-Clip Slots
    neck_in_cut = make_pointed_slot_z(0.0, -4.5, tr["z1"] - 1.5, nk["uch_w"], 11.0, 5.0)
    neck_key_cut = make_round_prism_z(0.0, 0.0, tr["z1"] - 0.55, nk["w"] + 0.4, nk["d"] + 0.4, 1.3, 4.8)
    torso_neck_clips = [
        make_box_c(-11.45, -7.9, tr["z1"] - 1.4, 2.3, 10.6, 3.4),
        make_box_c(+11.45, -7.9, tr["z1"] - 1.4, 2.3, 10.6, 3.4),
    ]

    # Upper Side Arm Teardrop Sockets (Z = 117.0, Ø10.0 mm through arm_boss to X=±31.5!)
    arm_cut_l = make_teardrop_x(+35.0, 0.0, tr["arm_z"], tr["arm_d"] * 0.5, 16.0, apex_dir_y=1.0)
    arm_cut_r = make_teardrop_x(-35.0, 0.0, tr["arm_z"], tr["arm_d"] * 0.5, 16.0, apex_dir_y=1.0)

    # Bottom Inboard Cylindrical Leg-Column Sockets + True Snap-Clip Pass Slots (Y=-5.8..+5.8)
    lg = dd["legs"]
    leg_cuts = []
    for side in (-1.0, 1.0):
        lx = side * lg["cx"]
        leg_cuts.append(make_box_c(lx, 0.0, tr["z0"] + 0.9, 10.2, 11.6, 2.6))
        leg_cuts.append(make_round_prism_z(lx, 0.0, tr["z0"] + 0.3, lg["w"] + 0.4, lg["d"] + 0.4, 1.2, 8.8))

    # Rear Hatch Pockets (hidden inner top snap pockets at X=±21.5 -> completely clear of ESP32 ±14.05!)
    ht_wb = rear_wb - 2.0 * jclr
    ht_wt = rear_wt - 2.0 * jclr
    ht_z0 = rear_z0 + jclr
    ht_z1 = rear_z1 - jclr
    ht_r = rear_r - jclr
    ht_y0 = tr["y1"] - 1.4  # +34.6
    hb_pkt_l = make_box_c(-16.0, ht_y0 + 0.5, ht_z0 - 0.8, 11.6, 1.8, 1.8)
    hb_pkt_r = make_box_c(+16.0, ht_y0 + 0.5, ht_z0 - 0.8, 11.6, 1.8, 1.8)
    ht_catch_l = make_box_c(-21.5, ht_y0 - 0.6, ht_z1 + 0.7, 9.4, 2.0, 1.5)
    ht_catch_r = make_box_c(+21.5, ht_y0 - 0.6, ht_z1 + 0.7, 9.4, 2.0, 1.5)
    h_pull_notch = make_box_c(0.0, tr["y1"] - 0.3, ht_z1 + 0.4, 14.0, 1.8, 1.8)

    torso_shell = cut_all(
        torso_outer,
        [torso_cav, neck_in_cut, neck_key_cut, arm_cut_l, arm_cut_r, hb_pkt_l, hb_pkt_r, ht_catch_l, ht_catch_r, h_pull_notch]
        + torso_neck_clips
        + front_cuts
        + leg_cuts,
    )

    # -----------------------------------------------------------------------
    # Torso-Body Internal Front Supports (All fuse directly into front/side walls -> 1 solid!)
    # -----------------------------------------------------------------------
    internals = []
    cradle_y0 = cav_y0 - 0.3

    # 1. SUNVOICE 3740 Speaker Square Flange Fence (starting just behind speaker face Y=-32.4 so 0 collision!)
    fw_in = k["fw"] + slip  # 54.3
    fh_in = k["fh"] + slip  # 54.3
    for sx_sign in (-1.0, 1.0):
        internals.append(make_box_c(sx_sign * (fw_in * 0.5 + 0.6), 0.5 * (cradle_y0 + (-28.8)), k["cz"], 1.2, (-28.8) - cradle_y0, fh_in + 2.4))
    for sz_sign in (-1.0, 1.0):
        internals.append(make_box_c(0.0, 0.5 * (cradle_y0 + (-28.8)), k["cz"] + sz_sign * (fh_in * 0.5 + 0.6), fw_in + 2.4, (-28.8) - cradle_y0, 1.2))

    # 2. Upper Horizontal ESP32-S3 Slide-In Rails (1.8 mm thickened + anchored full-height into side walls!)
    e = dd["esp"]
    esp_rx = e["w"] * 0.5 + slip * 0.5 + 1.15
    esp_pcb_zc = e["z_top"] - 1.0  # 130.0
    esp_y_start = cradle_y0
    esp_y_end = -4.0  # 30 mm stout front+wall-anchored slide rails; rear held by Hatch esp_brace_l/r
    esp_len = esp_y_end - esp_y_start
    esp_yc = 0.5 * (esp_y_start + esp_y_end)
    for side in (-1.0, 1.0):
        internals.append(make_box_c(side * (esp_rx + 0.55), esp_yc, esp_pcb_zc, 1.8, esp_len, 6.0))
        internals.append(make_box_c(side * (esp_rx - 1.0), esp_yc, esp_pcb_zc - 1.9, 1.05, esp_len, 1.05))
        internals.append(make_box_c(side * (esp_rx - 1.0), esp_yc, esp_pcb_zc + 1.9, 1.05, esp_len, 1.05))
        # Slim horizontal gusset web anchoring each ESP32 rail straight into curved Torso outer side wall
        internals.append(make_box_c(side * 26.8, esp_yc, esp_pcb_zc, 23.4, esp_len, 1.2))
    internals.append(make_box_c(0.0, 0.5 * (cradle_y0 + (-28.6)), esp_pcb_zc, 10.0, (-28.6) - cradle_y0, 2.2))

    # 3. Side-Wall Buttress Stops for Hatch-Mounted Hubs & Amp (anchored into outer X walls -> 0 freestanding sticks!)
    hb = dd["hub"]
    a = dd["amp"]
    hub_front_lim = hb["cy"] - hb["d"] * 0.5 - 1.0  # +13.75
    amp_front_lim = a["cy"] - a["d"] * 0.5 - 1.0    # +1.9
    for z_hub in (hb["z3"], hb["zg"]):
        internals.append(make_box_c(+35.0, 0.5 * (cradle_y0 + hub_front_lim), z_hub, 15.0, hub_front_lim - cradle_y0, 1.8))
    internals.append(make_box_c(-35.0, 0.5 * (cradle_y0 + amp_front_lim), a["cz"], 15.0, amp_front_lim - cradle_y0, 1.8))

    # 4. Arm Socket Bosses + Stout Front Wire Cleats & Side-Anchored Coupler Buttress
    for side in (-1.0, 1.0):
        arm_boss = make_box_c(side * 34.4, 0.5 * (cav_y0 + 7.5), tr["arm_z"], 5.8, 7.5 - cav_y0, 12.2)
        internals.append(arm_boss)
    wire_hook_1 = make_box_c(-18.0, cradle_y0 + 5.0, 107.0, 3.2, 10.0, 4.0)
    wire_hook_2 = make_box_c(+18.0, cradle_y0 + 5.0, 107.0, 3.2, 10.0, 4.0)
    coupler_rail = make_box_c(-35.0, 0.5 * (cradle_y0 + 4.0), 56.5, 16.0, 4.0 - cradle_y0, 1.8)
    torso_neck_catch_l = make_box_c(-14.2, 0.5 * (cradle_y0 + (-2.0)), tr["z1"] - 1.7, 3.4, (-2.0) - cradle_y0, 1.6)
    torso_neck_catch_r = make_box_c(+14.2, 0.5 * (cradle_y0 + (-2.0)), tr["z1"] - 1.7, 3.4, (-2.0) - cradle_y0, 1.6)
    torso_neck_pad = make_box_c(0.0, 0.5 * (cradle_y0 + 2.5), tr["z1"] - 2.95, 20.4, 2.5 - cradle_y0, 3.5)
    internals.extend([wire_hook_1, wire_hook_2, coupler_rail, torso_neck_catch_l, torso_neck_catch_r, torso_neck_pad])

    torso_with_ribs = fuse_all([torso_shell] + internals)
    outer_clip = make_chamfered_trapezoid_y(tr["y0"], tr["y1"], tr["wb"] - 0.1, tr["wt"] - 0.1, tr["z0"], tr["z1"], tr["r"], cham_front_out, cham_back)
    torso_body = torso_with_ribs.common(outer_clip)
    torso_body = cut_all(torso_body, [arm_cut_l, arm_cut_r, hb_pkt_l, hb_pkt_r, ht_catch_l, ht_catch_r, neck_in_cut, neck_key_cut] + torso_neck_clips + front_cuts + leg_cuts)

    # -----------------------------------------------------------------------
    # 2. Torso Back Hatch (Flush Tapered Door + Split Dual USB-C Pills + 11.5 mm Low-Strain Latches!)
    # Every internal cradle grows straight up in -Y from +Y=36.0 bed -> 0.0 mm2 overhangs!
    # -----------------------------------------------------------------------
    ht_y0_plate = ht_y0
    hatch_plate = make_chamfered_trapezoid_y(ht_y0_plate, tr["y1"], ht_wb, ht_wt, ht_z0, ht_z1, ht_r, 0.0, 0.3)
    hbt_l = make_box_c(-16.0, ht_y0 + 0.7, ht_z0 - 0.5, 10.6, 1.4, 1.3)
    hbt_r = make_box_c(+16.0, ht_y0 + 0.7, ht_z0 - 0.5, 10.6, 1.4, 1.3)
    # 11.5 mm low-strain XY flex snap latches at X=±21.5 behind top rim (ZERO collision with ESP32 ±14.05!)
    hsnp_arm_l = make_box_c(-21.5, ht_y0 - 0.4, ht_z1 - 5.2, 8.6, 1.2, 11.5)
    hsnp_arm_r = make_box_c(+21.5, ht_y0 - 0.4, ht_z1 - 5.2, 8.6, 1.2, 11.5)
    hsnp_l = make_box_c(-21.5, ht_y0 - 0.4, ht_z1 + 0.45, 8.6, 1.2, 1.15)
    hsnp_r = make_box_c(+21.5, ht_y0 - 0.4, ht_z1 + 0.45, 8.6, 1.2, 1.15)

    # Split Dual Upper-Back USB-C Pill Ports (-- --) aligned cleanly with ESP32-S3!
    usbc_z = e["z_top"] - 2.5  # 123.5 (USB-C connectors at Z=122.7..125.3 -> cleanly centered!)
    usbc_half_pitch = e["pill_pitch"] * 0.5  # 6.35
    usbc_pill_r = make_round_prism_y(-usbc_half_pitch, 0.5 * (ht_y0 + tr["y1"]), usbc_z, e["pill_w"], 8.0, e["pill_h"], 1.5)
    usbc_pill_l = make_round_prism_y(+usbc_half_pitch, 0.5 * (ht_y0 + tr["y1"]), usbc_z, e["pill_w"], 8.0, e["pill_h"], 1.5)

    hatch_internals = []
    hatch_fuse_y = ht_y0_plate + 0.8  # fuses 0.8 mm into hatch plate (+35.4)

    # Hatch-Mounted Isolated 3V3 & GND 6-Pin Hub Cradles (1.4 mm stout walls at +X)
    hub_in_w = hb["w"] + slip  # 18.1
    hub_in_h = hb["l"] + slip  # 25.3
    hub_rail_y0 = hb["cy"]       # +24.0 (stout 11.4 mm cradle walls, 0 overhangs!)
    hub_in_x = hb["cx"] - hub_in_w * 0.5 - 0.80
    hub_out_x = hb["cx"] + hub_in_w * 0.5 + 0.80
    for z_hub in (hb["z3"], hb["zg"]):
        zb_w = z_hub - hub_in_h * 0.5 - 0.95
        zt_w = z_hub + hub_in_h * 0.5 + 0.95
        hatch_internals.append(make_box_c(hub_in_x, 0.5 * (hub_rail_y0 + hatch_fuse_y), z_hub, 1.4, hatch_fuse_y - hub_rail_y0, hub_in_h + 3.3))
        hatch_internals.append(make_box_c(hub_out_x, 0.5 * (hub_rail_y0 + hatch_fuse_y), z_hub, 1.4, hatch_fuse_y - hub_rail_y0, hub_in_h + 3.3))
        hatch_internals.append(make_box_c(hb["cx"], 0.5 * (hub_rail_y0 + hatch_fuse_y), zb_w, hub_in_w + 3.0, hatch_fuse_y - hub_rail_y0, 1.4))
        hatch_internals.append(make_box_c(hb["cx"], 0.5 * (hub_rail_y0 + hatch_fuse_y), zt_w, hub_in_w + 3.0, hatch_fuse_y - hub_rail_y0, 1.4))
        # Direct rear hold-down pad on hatch
        hatch_internals.append(make_box_c(hb["cx"], 0.5 * (hb["cy"] + hb["d"] * 0.5 + 0.8 + hatch_fuse_y), z_hub, 5.0, hatch_fuse_y - (hb["cy"] + hb["d"] * 0.5 + 0.8), 6.0))
    # Solid continuous plastic isolation divider bar between 3V3 & GND hubs!
    hatch_internals.append(make_box_c(hb["cx"], 0.5 * (14.0 + hatch_fuse_y), 0.5 * (hb["z3"] + hb["zg"]), hub_in_w + 3.0, hatch_fuse_y - 14.0, 3.2))

    # Hatch-Mounted MAX98357A Amp Cradle (1.4 mm stout walls at -X)
    amp_in_w = a["w"] + 1.3  # 19.2
    amp_in_h = a["h"] + slip  # 32.1
    amp_rail_y0 = a["cy"] + 1.0  # +19.0 (stout 16.4 mm cradle walls, 0 overhangs!)
    amp_in_x = a["cx"] + amp_in_w * 0.5 + 0.80
    amp_out_x = a["cx"] - amp_in_w * 0.5 - 0.80
    a_zb = a["cz"] - amp_in_h * 0.5 - 0.95
    a_zt = a["cz"] + amp_in_h * 0.5 + 0.95
    hatch_internals.append(make_box_c(amp_in_x, 0.5 * (amp_rail_y0 + hatch_fuse_y), a["cz"], 1.4, hatch_fuse_y - amp_rail_y0, amp_in_h + 3.3))
    hatch_internals.append(make_box_c(amp_out_x, 0.5 * (amp_rail_y0 + hatch_fuse_y), a["cz"], 1.4, hatch_fuse_y - amp_rail_y0, amp_in_h + 3.3))
    hatch_internals.append(make_box_c(a["cx"], 0.5 * (amp_rail_y0 + hatch_fuse_y), a_zb, amp_in_w + 3.0, hatch_fuse_y - amp_rail_y0, 1.4))
    hatch_internals.append(make_box_c(a["cx"], 0.5 * (amp_rail_y0 + hatch_fuse_y), a_zt, amp_in_w + 3.0, hatch_fuse_y - amp_rail_y0, 1.4))
    hatch_internals.append(make_box_c(a["cx"], 0.5 * (a["cy"] + a["d"] * 0.5 + 0.6 + hatch_fuse_y), a["cz"], 5.0, hatch_fuse_y - (a["cy"] + a["d"] * 0.5 + 0.6), 6.0))

    # Speaker & ESP32 Rear Hold-Down Braces (stout >=4.4 mm beams)
    spk_brace_l = make_box_c(-6.5, 0.5 * (hatch_fuse_y + 13.8), k["cz"] + 15.0, 4.4, hatch_fuse_y - 13.8, 4.6)
    spk_brace_r = make_box_c(+6.5, 0.5 * (hatch_fuse_y + 13.8), k["cz"] + 15.0, 4.4, hatch_fuse_y - 13.8, 4.6)
    esp_brace_l = make_box_c(-10.0, 0.5 * (32.0 + hatch_fuse_y), e["z_top"] - 10.0, 4.0, hatch_fuse_y - 32.0, 4.4)
    esp_brace_r = make_box_c(+10.0, 0.5 * (32.0 + hatch_fuse_y), e["z_top"] - 10.0, 4.0, hatch_fuse_y - 32.0, 4.4)

    torso_hatch = fuse_all([hatch_plate, hbt_l, hbt_r, hsnp_arm_l, hsnp_arm_r, hsnp_l, hsnp_r, spk_brace_l, spk_brace_r, esp_brace_l, esp_brace_r] + hatch_internals)
    torso_hatch = cut_all(torso_hatch, [usbc_pill_r, usbc_pill_l])

    return torso_body, torso_hatch


# ---------------------------------------------------------------------------
# Inboard Cylindrical Legs, 360-Rot Track Pods, and 3D Jointed Full-Scale Arms
# ---------------------------------------------------------------------------

def _forearm_basis(side: float) -> tuple[App.Vector, App.Vector, App.Vector, App.Vector, float]:
    """Return shared orthonormal (E_sock, u_dir, v_dir, n_out, f_len) for Forearm R (-1) and L (+1)."""
    if side < 0:
        # Right waving arm (-X): flares boldly outboard (-X) and UP (+Z)
        e_sock = App.Vector(-60.5, -3.0, 99.0)
        u_dir = App.Vector(-0.42, -0.14, 0.896).normalize()
        v_raw = App.Vector(0.0, -1.0, 0.0)
        v_dir = (v_raw - u_dir * v_raw.dot(u_dir)).normalize()
        n_out = u_dir.cross(v_dir).normalize()
        if n_out.x > 0:
            n_out = n_out * (-1.0)
            v_dir = u_dir.cross(n_out).normalize()
        return e_sock, u_dir, v_dir, n_out, 36.0
    else:
        # Left resting arm (+X): sweeps forward (-Y) and gently down (-Z), clearing 360-deg track (Z>65.1)
        e_sock = App.Vector(+60.5, +4.0, 96.0)
        u_dir = App.Vector(-0.10, -0.78, -0.618).normalize()
        v_raw = App.Vector(0.0, 0.0, -1.0)
        v_dir = (v_raw - u_dir * v_raw.dot(u_dir)).normalize()
        n_out = u_dir.cross(v_dir).normalize()
        if n_out.x < 0:
            n_out = n_out * (-1.0)
            v_dir = n_out.cross(u_dir).normalize()
        return e_sock, u_dir, v_dir, n_out, 20.5


def build_limbs_and_tracks(dd: dict) -> tuple[Part.Shape, Part.Shape, Part.Shape, Part.Shape, Part.Shape, Part.Shape, Part.Shape]:
    lg = dd["legs"]
    tr = dd["torso"]
    ac = dd["arms"]

    # 1. V3_4a_Leg_Columns_LR (Inboard Cylindrical Legs Ø18 mm at X=±23.0, Z=13..46 + Stepped 360-Rot Axle!)
    legs_list = []
    for side in (-1.0, 1.0):
        lx = side * lg["cx"]  # ±23.0
        x_in = lx - side * (lg["w"] * 0.5)   # ±14.0
        x_mid = lx + side * 0.0              # ±23.0
        x_out = lx + side * (lg["w"] * 0.5)  # ±32.0

        def _leg_wire_x(x_val: float, dy_w: float, z_bot: float, r_c: float) -> Part.Wire:
            hy = dy_w * 0.5
            r_c = min(r_c, hy - 0.1)
            pts_l = [
                App.Vector(x_val, -hy + r_c, z_bot),
                App.Vector(x_val, +hy - r_c, z_bot),
                App.Vector(x_val, +hy, z_bot + r_c),
                App.Vector(x_val, +hy, lg["z1"]),
                App.Vector(x_val, -hy, lg["z1"]),
                App.Vector(x_val, -hy, z_bot + r_c),
            ]
            a_l = [
                App.Vector(x_val, +hy - r_c + r_c * math.cos(-math.pi / 4), z_bot + r_c + r_c * math.sin(-math.pi / 4)),
                App.Vector(x_val, -hy + r_c + r_c * math.cos(5 * math.pi / 4), z_bot + r_c + r_c * math.sin(5 * math.pi / 4)),
            ]
            return Part.Wire([
                Part.makeLine(pts_l[0], pts_l[1]),
                Part.Arc(pts_l[1], a_l[0], pts_l[2]).toShape(),
                Part.makeLine(pts_l[2], pts_l[3]),
                Part.makeLine(pts_l[3], pts_l[4]),
                Part.makeLine(pts_l[4], pts_l[5]),
                Part.Arc(pts_l[5], a_l[1], pts_l[0]).toShape(),
            ])

        # Smooth 4-section cylinder-like loft with wide flat inner strip for >=1000 mm2 bed adhesion
        col = Part.makeLoft([
            _leg_wire_x(x_in, 16.6, lg["z0"] - 0.6, 4.4),
            _leg_wire_x(x_in + side * 2.8, lg["d"], lg["z0"], 8.6),
            _leg_wire_x(x_mid + side * 3.8, lg["d"], lg["z0"] + 0.6, 8.6),
            _leg_wire_x(x_out, 15.6, lg["z0"] + 2.2, 7.2),
        ], True, True)

        # Open-sky vertical wire channel + central leg weight pocket (Z=30..39, above collar -> 0 overhangs!)
        x_wire_in = lx + side * 2.0
        x_wire_out = x_out + side * 2.0
        wire_uch = make_box_c(0.5 * (x_wire_in + x_wire_out), 0.0, 40.0, abs(x_wire_out - x_wire_in), 4.2, 18.0)
        leg_wt_pkt = make_box_c(0.5 * (lx + side * 2.5 + x_wire_out), 0.0, 34.8, abs(x_wire_out - (lx + side * 2.5)), 11.0, 11.6)
        x_rel_in = lx - side * 3.8
        x_rel_out = x_out + side * 4.0
        rel_xc = 0.5 * (x_rel_in + x_rel_out)
        rel_xw = abs(x_rel_out - x_rel_in)
        relief_cuts = [
            leg_wt_pkt,
            make_box_c(rel_xc, -7.8, 43.1, rel_xw, 4.5, 6.2),
            make_box_c(rel_xc, +7.8, 43.1, rel_xw, 4.5, 6.2),
            make_box_c(rel_xc, -3.15, 43.1, rel_xw, 2.0, 6.2),
            make_box_c(rel_xc, +3.15, 43.1, rel_xw, 2.0, 6.2),
        ]
        step = make_round_prism_z(lx, 0.0, lg["z1"] + 0.35, lg["w"] - 0.8, lg["d"] - 0.8, 0.7, 8.4)
        # True 9.5 mm XY-plane cantilevered snap arms + 38-deg lead-in underhooks (0 overhangs!)
        snap_f = make_box_c(lx, -4.85, tr["z0"] - 1.2, 7.6, 1.3, 9.4)
        snap_b = make_box_c(lx, +4.85, tr["z0"] - 1.2, 7.6, 1.3, 9.4)
        def _ridge_trap(y_in: float, y_out: float) -> Part.Shape:
            x0_r, x1_r = lx - side * 3.8, lx + side * 3.8
            x_ch = lx - side * 2.0
            return Part.Face(Part.Wire([
                Part.makeLine(App.Vector(x0_r, y_in, tr["z0"] + 1.9), App.Vector(x1_r, y_in, tr["z0"] + 1.9)),
                Part.makeLine(App.Vector(x1_r, y_in, tr["z0"] + 1.9), App.Vector(x1_r, y_out, tr["z0"] + 1.9)),
                Part.makeLine(App.Vector(x1_r, y_out, tr["z0"] + 1.9), App.Vector(x_ch, y_out, tr["z0"] + 1.9)),
                Part.makeLine(App.Vector(x_ch, y_out, tr["z0"] + 1.9), App.Vector(x0_r, y_in, tr["z0"] + 1.9)),
            ])).extrude(App.Vector(0.0, 0.0, 1.4))
        ridge_f = _ridge_trap(-5.5, -6.8)
        ridge_b = _ridge_trap(+5.5, +6.8)

        # Stepped Coaxial 360-Rot Axle inside leg profile + 1.5mm Root Cone + Seated Split-Barb Shaft
        collar_x0 = lx + side * 7.0
        collar_x1 = side * (lg["tr_in_x"] - 1.5)  # ±44.5
        collar = make_cyl_x(0.5 * (collar_x0 + collar_x1), 0.0, lg["axle_z"], 6.5, abs(collar_x1 - collar_x0) + 1.0)
        root_cone = Part.makeCone(7.2, 6.5, 1.5, App.Vector(lx + side * 7.5, 0.0, lg["axle_z"]), App.Vector(side, 0, 0))
        shaft_end = side * (lg["tr_in_x"] + 14.5)  # ±60.5
        shaft = make_cyl_x(0.5 * (collar_x1 + shaft_end), 0.0, lg["axle_z"], lg["axle_d"] * 0.5, abs(shaft_end - collar_x1) + 1.5)
        tip_c1 = Part.makeCone(lg["axle_d"] * 0.5, lg["axle_d"] * 0.5 + 0.72, 1.2, App.Vector(side * (lg["tr_in_x"] + 9.4), 0.0, lg["axle_z"]), App.Vector(side, 0, 0))
        tip_c2 = Part.makeCone(lg["axle_d"] * 0.5 + 0.72, lg["axle_d"] * 0.5, 1.0, App.Vector(side * (lg["tr_in_x"] + 10.6), 0.0, lg["axle_z"]), App.Vector(side, 0, 0))
        tip_slit = make_box_c(side * (lg["tr_in_x"] + 12.2), 0.0, lg["axle_z"], 13.5, 1.8, lg["axle_d"] + 3.0)

        leg_part = cut_all(fuse_all([col, step, snap_f, snap_b, ridge_f, ridge_b, collar, root_cone, shaft, tip_c1, tip_c2]), [wire_uch, tip_slit] + relief_cuts)
        legs_list.append(leg_part)
    legs_pair = fuse_all(legs_list)

    # 2. V3_4b_Track_Pods_LR (84L x 28W x 60H Chunky 360-Rot Pods), V3_4c_Track_Side_Plates_LR & V3_4d_Track_Wheel_Rings_LR
    tracks_list = []
    side_plates_list = []
    wheel_rings_list = []
    floor_clip = make_box_c(0.0, 0.0, -50.0, 360.0, 360.0, 100.0)
    for side in (-1.0, 1.0):
        tx_in = side * lg["tr_in_x"]  # ±46.0
        tx_mid = side * (lg["tr_in_x"] + lg["tr_w"] * 0.5)  # ±60.0
        tx_out = side * (lg["tr_in_x"] + lg["tr_w"])        # ±74.0

        # 84.0 L x 60.0 H rounded triangle (sweep radius 43.6 mm around axle (0, 21.5) -> Z_max=65.1)
        pts_c = [(-30.5, 11.5), (+30.5, 11.5), (0.0, 48.5)]
        r_trk = 11.5

        def make_track_prism(x0_val, dx_val, inset=0.0):
            r_cur = max(2.0, r_trk - inset)
            def tang_edge(c1, c2):
                dx, dz = c2[0] - c1[0], c2[1] - c1[1]
                L = math.hypot(dx, dz)
                nx, nz = dz / L, -dx / L
                return (c1[0] + r_cur * nx, c1[1] + r_cur * nz), (c2[0] + r_cur * nx, c2[1] + r_cur * nz), (nx, nz)
            e0_p1, e0_p2, n0 = tang_edge(pts_c[0], pts_c[1])
            e1_p1, e1_p2, n1 = tang_edge(pts_c[1], pts_c[2])
            e2_p1, e2_p2, n2 = tang_edge(pts_c[2], pts_c[0])
            def arc_mid(c, na, nb):
                aa, ab = math.atan2(na[1], na[0]), math.atan2(nb[1], nb[0])
                while ab < aa:
                    ab += 2 * math.pi
                am = 0.5 * (aa + ab)
                return (c[0] + r_cur * math.cos(am), c[1] + r_cur * math.sin(am))
            m0 = arc_mid(pts_c[0], n2, n0)
            m1 = arc_mid(pts_c[1], n0, n1)
            m2 = arc_mid(pts_c[2], n1, n2)
            def PV(pt):
                return App.Vector(x0_val, pt[0], pt[1])
            wire = Part.Wire([
                Part.makeLine(PV(e0_p1), PV(e0_p2)),
                Part.Arc(PV(e0_p2), PV(m1), PV(e1_p1)).toShape(),
                Part.makeLine(PV(e1_p1), PV(e1_p2)),
                Part.Arc(PV(e1_p2), PV(m2), PV(e2_p1)).toShape(),
                Part.makeLine(PV(e2_p1), PV(e2_p2)),
                Part.Arc(PV(e2_p2), PV(m0), PV(e0_p1)).toShape(),
            ])
            return Part.Face(wire).extrude(App.Vector(dx_val, 0.0, 0.0)).cut(floor_clip)

        x_start = min(tx_in, tx_out)
        pod_body = make_track_prism(x_start, lg["tr_w"], inset=0.0)
        # Deep hollow interior on open inner face (tx_in) -> 1.30 mm outer face + 1.75 mm belt wall
        pod_hollow_x0 = (tx_in - 1.0) if side > 0 else (tx_out + 1.30)
        pod_hollow = make_track_prism(pod_hollow_x0, lg["tr_w"] - 0.30, inset=1.75)
        axle_boss = make_cyl_x(tx_mid, 0.0, lg["axle_z"], 7.35, lg["tr_w"])

        # Deep 1.2 mm 3D tread lugs wrapping straight across +-X around perimeter (0 overhangs!)
        grooves = []
        for gy in range(-28, 30, 6):
            grooves.append(make_box_c(tx_mid, float(gy), 0.0, lg["tr_w"] + 2.0, 2.2, 2.2))
        for i in range(9):
            frac = (i + 0.5) / 9.0
            yf = -39.5 * (1.0 - frac) + (-7.5) * frac
            zf = 10.5 * (1.0 - frac) + 56.0 * frac
            lug_f = make_box_c(tx_mid, 0.0, 0.0, lg["tr_w"] + 2.0, 2.2, 2.4)
            lug_f.rotate(App.Vector(tx_mid, 0.0, 0.0), App.Vector(1, 0, 0), -40.0)
            lug_f.translate(App.Vector(0.0, yf, zf))
            lug_b = make_box_c(tx_mid, 0.0, 0.0, lg["tr_w"] + 2.0, 2.2, 2.4)
            lug_b.rotate(App.Vector(tx_mid, 0.0, 0.0), App.Vector(1, 0, 0), +40.0)
            lug_b.translate(App.Vector(0.0, -yf, zf))
            grooves.extend([lug_f, lug_b])

        # 0.28 mm crisp engraved dark roller rings on outer face (0 overhangs!)
        roller_cuts = []
        for ry_w, rz_w in [(-30.5, 11.5), (+30.5, 11.5)]:
            for r_out_g, r_in_g in [(7.2, 6.2), (4.2, 3.2)]:
                go = make_cyl_x(tx_out, ry_w, rz_w, r_out_g, 0.56)
                gi = make_cyl_x(tx_out, ry_w, rz_w, r_in_g, 0.90)
                roller_cuts.append(go.cut(gi))

        # Locating pin holes (Ø2.64 for 0.12 mm press-fit) on flat outer face for White Track Side-Plate
        pin_hole_1 = make_cyl_x(tx_out - side * 0.8, -14.0, 12.0, 1.32, 2.8)
        pin_hole_2 = make_cyl_x(tx_out - side * 0.8, +14.0, 12.0, 1.32, 2.8)

        bore = make_cyl_x(tx_in + side * 4.5, 0.0, lg["axle_z"], lg["bore_d"] * 0.5, 9.2)
        catch_step = make_cyl_x(tx_in + side * 13.0, 0.0, lg["axle_z"], lg["bore_d"] * 0.5 + 0.65, 6.2)
        catch_cone_step = Part.makeCone(
            lg["bore_d"] * 0.5 + 0.65, lg["bore_d"] * 0.5, 1.0,
            App.Vector(tx_in + side * 9.9, 0.0, lg["axle_z"]),
            App.Vector(-side, 0, 0),
        )
        catch_cone_in = Part.makeCone(
            lg["bore_d"] * 0.5, lg["bore_d"] * 0.5 + 0.65, 1.2,
            App.Vector(tx_in + side * 16.1, 0.0, lg["axle_z"]),
            App.Vector(-side, 0, 0),
        )
        # Open-side N20 motor pocket inside inner half (|X| = 46..59 -> 0 overhangs!)
        n20_bay = make_box_c(tx_in + side * (lg["n20_h"] * 0.5 + 0.5), -14.0, lg["axle_z"] + 15.0, lg["n20_h"] + 2.5, lg["n20_len"] + 6.0, lg["n20_w"] + 6.0)

        pod_part = pod_body.cut(pod_hollow).fuse(axle_boss)
        pod_part = cut_all(pod_part, grooves + roller_cuts + [pin_hole_1, pin_hole_2, bore, catch_step, catch_cone_step, catch_cone_in, n20_bay])
        tracks_list.append(pod_part)

        # V3_4c_Track_Side_Plates_LR (White outer triangle with twin Ø16.4 roller cutouts + 0.12 mm press-fit pins)
        sp_x0 = tx_out if side > 0 else (tx_out - 1.2)
        plate = make_track_prism(sp_x0, 1.2, inset=5.2)
        sp_cuts = [
            make_cyl_x(tx_out + side * 0.6, -30.5, 11.5, 8.2, 3.0),
            make_cyl_x(tx_out + side * 0.6, +30.5, 11.5, 8.2, 3.0),
            make_cyl_x(tx_out + side * 0.6, -5.5, 47.0, 1.32, 3.0),
            make_cyl_x(tx_out + side * 0.6, +5.5, 47.0, 1.32, 3.0),
        ]
        sp_pin_1 = make_cyl_x(tx_out - side * 0.9, -14.0, 12.0, 1.20, 2.0)
        sp_pin_2 = make_cyl_x(tx_out - side * 0.9, +14.0, 12.0, 1.20, 2.0)
        sp_part = cut_all(fuse_all([plate, sp_pin_1, sp_pin_2]), sp_cuts)
        side_plates_list.append(sp_part)

        # V3_4d_Track_Wheel_Rings_LR (Teal top track wheel donut, flat outer face + 0.12 mm press-fit pins)
        wr_x0 = tx_out + side * 1.2
        wr_disc = make_cyl_x(wr_x0 + side * 0.7, 0.0, 47.0, 8.5, 1.4)
        wr_hole = make_cyl_x(wr_x0 + side * 0.7, 0.0, 47.0, 4.8, 3.0)
        wr_pin_1 = make_cyl_x(wr_x0 - side * 0.50, -5.5, 47.0, 1.20, 1.1)
        wr_pin_2 = make_cyl_x(wr_x0 - side * 0.50, +5.5, 47.0, 1.20, 1.1)
        wheel_rings_list.append(fuse_all([wr_disc.cut(wr_hole), wr_pin_1, wr_pin_2]))

    tracks_pair = fuse_all(tracks_list)
    track_plates_pair = fuse_all(side_plates_list)
    track_rings_pair = fuse_all(wheel_rings_list)

    # 3. V3_5a_Upper_Arms_LR (Flush Ø30 Shoulder + Ø17 Upper Arm), V3_5b_Shoulder_Caps_LR (Teal Ø20.5) & V3_5c_Forearms_LR (Dark 3D Jointed Claws)
    upper_arms_list = []
    shcaps_list = []
    forearms_list = []

    for side in (-1.0, 1.0):
        ax_in = side * 39.5   # 0.9 mm flush clearance to torso shoulder 38.6 -> ZERO exposed stick!
        ax_out = side * 60.5  # Flat outer print bed face
        sh_z = tr["arm_z"]    # 117.0

        # 4-tier <=39-deg spherical shoulder hub (Ø30 -> Ø20 inner rim) flat on ax_out
        sh_tiers = [
            (0.0, 11.5, 15.0),
            (11.5, 3.5, 13.8),
            (15.0, 3.0, 12.0),
            (18.0, 3.0, 10.0),
        ]
        sh_parts = []
        for off_x, dx_w, rad_s in sh_tiers:
            xm = ax_out - side * (off_x + dx_w * 0.5)
            sh_parts.append(make_cyl_x(xm, 0.0, sh_z, rad_s, dx_w))
        hub_body = fuse_all(sh_parts)
        # Weight-saving open inner annular pocket (faces UP +Z_bed during printing -> 0 overhangs!)
        pock_out = make_cyl_x(ax_in + side * 8.6, 0.0, sh_z, 13.0, 18.2)
        pock_in = make_cyl_x(ax_in + side * 8.6, 0.0, sh_z, 6.2, 20.2)
        hub_pocket = pock_out.cut(pock_in)

        # 360-Rotatable Split-Barb Torso Socket Peg (extends inside arm_boss X=±31.5 to ±29.0, barb R=5.55!)
        peg = make_cyl_x(ax_in - side * 5.25, 0.0, sh_z, ac["peg_d"] * 0.5, 11.5)
        sh_barb1 = Part.makeCone(ac["peg_d"] * 0.5, 5.55, 1.2, App.Vector(ax_in - side * 8.4, 0.0, sh_z), App.Vector(-side, 0, 0))
        sh_barb2 = Part.makeCone(5.55, 4.4, 0.9, App.Vector(ax_in - side * 9.6, 0.0, sh_z), App.Vector(-side, 0, 0))
        sh_slit = make_box_c(ax_in - side * 6.5, 0.0, sh_z, 8.5, 1.8, 12.0)

        # Chunky Ø17 mm Upper Arm Bicep (flat on ax_out = ±60.5, stepping inward 14.5 mm to ±46.0)
        bicep_tiers = [
            (0.0, 8.5, 1.00),
            (8.5, 3.2, 0.85),
            (11.7, 2.8, 0.65),
        ]
        def make_capsule_x(pa: App.Vector, pb: App.Vector, rad: float) -> Part.Shape:
            tiers = []
            dvec = pb - pa
            L = dvec.Length
            p_perp = App.Vector(0.0, -dvec.z / L, dvec.y / L)
            for off_x, dx_w, scale_r in bicep_tiers:
                r_s = max(1.2, rad * scale_r)
                xo = ax_out - side * off_x
                xi = ax_out - side * (off_x + dx_w)
                x0_t = min(xo, xi)
                xm_t = 0.5 * (xo + xi)
                ca = make_cyl_x(xm_t, pa.y, pa.z, r_s, dx_w)
                cb = make_cyl_x(xm_t, pb.y, pb.z, r_s, dx_w)
                pts = [pa + p_perp * r_s, pb + p_perp * r_s, pb - p_perp * r_s, pa - p_perp * r_s]
                pts = [App.Vector(x0_t, q.y, q.z) for q in pts]
                bar = Part.Face(Part.Wire([Part.makeLine(pts[i], pts[(i + 1) % 4]) for i in range(4)])).extrude(App.Vector(dx_w, 0.0, 0.0))
                tiers.append(fuse_all([ca, cb, bar]))
            return fuse_all(tiers)

        e_sock, u_f, v_f, n_out, f_len = _forearm_basis(side)
        p_sh = App.Vector(ax_out, 0.0, sh_z)
        p_el = App.Vector(ax_out, e_sock.y, e_sock.z)
        upper_bicep = make_capsule_x(p_sh, p_el, ac["upper_d"] * 0.5)

        # D-Keyed Elbow Socket with Internal Undercut Catch Chamber (0.20 mm key + barb lock + 38-deg conical roof!)
        n_in = n_out * (-1.0)
        sock_mouth = Part.makeCylinder(4.25, 7.0, e_sock + n_out * 3.0, n_in)
        sock_d_block = Part.Face(Part.Wire([
            Part.makeLine(e_sock + n_out * 3.0 + u_f * (-5.0) + v_f * 3.25, e_sock + n_out * 3.0 + u_f * (+5.0) + v_f * 3.25),
            Part.makeLine(e_sock + n_out * 3.0 + u_f * (+5.0) + v_f * 3.25, e_sock + n_out * 3.0 + u_f * (+5.0) + v_f * 5.0),
            Part.makeLine(e_sock + n_out * 3.0 + u_f * (+5.0) + v_f * 5.0, e_sock + n_out * 3.0 + u_f * (-5.0) + v_f * 5.0),
            Part.makeLine(e_sock + n_out * 3.0 + u_f * (-5.0) + v_f * 5.0, e_sock + n_out * 3.0 + u_f * (-5.0) + v_f * 3.25),
        ])).extrude(n_in * 7.0)
        sock_bore = sock_mouth.cut(sock_d_block)
        sock_catch = Part.makeCylinder(4.70, 3.2, e_sock + n_in * 4.0, n_in)
        sock_cone = Part.makeCone(4.70, 0.4, 5.5, e_sock + n_in * 7.2, n_in)
        shcap_hole = make_cyl_x(ax_out - side * 1.2, 0.0, sh_z, 1.32, 2.8)

        uarm_solid = cut_all(fuse_all([hub_body, upper_bicep, peg, sh_barb1, sh_barb2]), [hub_pocket, sh_slit, sock_bore, sock_catch, sock_cone, shcap_hole])
        upper_arms_list.append(uarm_solid)

        # V3_5b_Shoulder_Caps_LR (Big Ø20.5 Teal Flat-Face Caps + 0.12 mm press-fit pin)
        scap_disc = make_cyl_x(ax_out + side * 1.0, 0.0, sh_z, ac["cap_d"] * 0.5, 2.0)
        scap_pin = make_cyl_x(ax_out - side * 1.1, 0.0, sh_z, 1.20, 2.4)
        shcaps_list.append(fuse_all([scap_disc, scap_pin]))

        # V3_5c_Forearms_LR (Dark Charcoal 3D Angled Forearm + D-Keyed Snap-Barb Elbow + 28 mm Claw, 0.000 mm3 @ Upper_Arm!)
        # Offset inner cuff face (t = 11.0 mm) to e_sock + n_out * 4.2 so tilted elbow clears |X|=60.5 completely!
        fore_t = 11.0
        p_bed = e_sock + n_out * (fore_t + 4.2)
        f_tiers = [
            (0.0, 6.4, 1.00),
            (6.4, 2.6, 0.85),
            (9.0, 2.0, 0.65),
        ]

        def make_forearm_cap(ua: float, va: float, ub: float, vb: float, rad: float) -> Part.Shape:
            tiers = []
            du, dv = ub - ua, vb - va
            L = math.hypot(du, dv)
            pu, pv = -dv / L, du / L
            for off_t, dt, scale_r in f_tiers:
                r_s = max(1.2, rad * scale_r)
                t_eff = dt + 0.25 if off_t < 9.0 else dt  # slight Z overlap guarantees clean single B-Rep fusion
                base = p_bed + n_in * off_t
                ca_p = base + u_f * ua + v_f * va
                cb_p = base + u_f * ub + v_f * vb
                c1 = Part.makeCylinder(r_s, t_eff, ca_p, n_in)
                c2 = Part.makeCylinder(r_s, t_eff, cb_p, n_in)
                q1 = ca_p + u_f * (pu * r_s) + v_f * (pv * r_s)
                q2 = cb_p + u_f * (pu * r_s) + v_f * (pv * r_s)
                q3 = cb_p - u_f * (pu * r_s) - v_f * (pv * r_s)
                q4 = ca_p - u_f * (pu * r_s) - v_f * (pv * r_s)
                bar = Part.Face(Part.Wire([Part.makeLine(q1, q2), Part.makeLine(q2, q3), Part.makeLine(q3, q4), Part.makeLine(q4, q1)])).extrude(n_in * t_eff)
                tiers.append(fuse_all([c1, c2, bar]))
            return fuse_all(tiers)

        # Chunky forearm barrel (Ø16.5 mm -> r = 8.25) + palm hub
        f_barrel = make_forearm_cap(0.0, 0.0, f_len, 0.0, ac["fore_d"] * 0.5)
        palm = Part.makeCylinder(8.0, 9.2, p_bed + u_f * f_len, n_in)
        palm_dome = Part.makeCylinder(6.2, 11.0, p_bed + u_f * f_len, n_in)
        f1 = fuse_all([
            make_forearm_cap(f_len - 1.5, +4.8, f_len + 13.5, +11.2, 3.6),
            make_forearm_cap(f_len + 13.5, +11.2, f_len + 23.0, +5.8, 3.2),
        ])
        f2 = fuse_all([
            make_forearm_cap(f_len - 1.5, -4.8, f_len + 13.5, -11.2, 3.6),
            make_forearm_cap(f_len + 13.5, -11.2, f_len + 23.0, -5.8, 3.2),
        ])
        # Articulated pivot cuff + D-Keyed Split-Barb Elbow Peg (locks firmly against anti-rotation D & snap-barb!)
        el_cuff = Part.makeCylinder(5.4, 0.8, e_sock + n_out * 4.4, n_in)
        peg_shaft = Part.makeCylinder(4.05, 10.6, e_sock + n_out * 5.0, n_in)
        peg_d_flat = Part.Face(Part.Wire([
            Part.makeLine(e_sock + n_out * 4.5 + u_f * (-5.0) + v_f * 3.05, e_sock + n_out * 4.5 + u_f * (+5.0) + v_f * 3.05),
            Part.makeLine(e_sock + n_out * 4.5 + u_f * (+5.0) + v_f * 3.05, e_sock + n_out * 4.5 + u_f * (+5.0) + v_f * 5.0),
            Part.makeLine(e_sock + n_out * 4.5 + u_f * (+5.0) + v_f * 5.0, e_sock + n_out * 4.5 + u_f * (-5.0) + v_f * 5.0),
            Part.makeLine(e_sock + n_out * 4.5 + u_f * (-5.0) + v_f * 5.0, e_sock + n_out * 4.5 + u_f * (-5.0) + v_f * 3.05),
        ])).extrude(n_in * 11.5)
        el_barb1 = Part.makeCone(4.05, 4.52, 1.0, e_sock + n_in * 4.3, n_in)
        el_barb2 = Part.makeCone(4.52, 3.80, 0.9, e_sock + n_in * 5.3, n_in)
        # Central flex slit along v_f (depth 2.0..6.8 inside Upper_Arm)
        el_slit = Part.Face(Part.Wire([
            Part.makeLine(e_sock + n_in * 2.0 + u_f * (-0.8) + v_f * (-5.0), e_sock + n_in * 2.0 + u_f * (+0.8) + v_f * (-5.0)),
            Part.makeLine(e_sock + n_in * 2.0 + u_f * (+0.8) + v_f * (-5.0), e_sock + n_in * 2.0 + u_f * (+0.8) + v_f * (+5.0)),
            Part.makeLine(e_sock + n_in * 2.0 + u_f * (+0.8) + v_f * (+5.0), e_sock + n_in * 2.0 + u_f * (-0.8) + v_f * (+5.0)),
            Part.makeLine(e_sock + n_in * 2.0 + u_f * (-0.8) + v_f * (+5.0), e_sock + n_in * 2.0 + u_f * (-0.8) + v_f * (-5.0)),
        ])).extrude(n_in * 5.2)
        elbow_peg_full = fuse_all([el_cuff, peg_shaft.cut(peg_d_flat), el_barb1, el_barb2]).cut(el_slit)
        forearms_list.append(fuse_all([f_barrel, palm, palm_dome, f1, f2, elbow_peg_full]))

    upper_arms_pair = fuse_all(upper_arms_list)
    shcaps_pair = fuse_all(shcaps_list)
    forearms_pair = fuse_all(forearms_list)
    return legs_pair, tracks_pair, track_plates_pair, track_rings_pair, upper_arms_pair, shcaps_pair, forearms_pair


# ---------------------------------------------------------------------------
# Automated Verification Suite (Valid Solids, Fit, Interlocks, Wire Slack)
# ---------------------------------------------------------------------------

def _tight_bbox(shp: Part.Shape) -> tuple[float, float, float]:
    pts = shp.tessellate(0.4)[0]
    xs = [p.x for p in pts]
    ys = [p.y for p in pts]
    zs = [p.z for p in pts]
    return max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)


def verify_all(shells: dict[str, Part.Shape], hw_mockups: dict[str, tuple[Part.Shape, str]], dd: dict) -> None:
    print("\n=== Automated OpenCASCADE B-Rep & Fit Verification (Robo V3) ===")
    failures = []
    pair_parts = {
        "V3_1e_Ear_Caps_LR",
        "V3_4a_Leg_Columns_LR",
        "V3_4b_Track_Pods_LR",
        "V3_4c_Track_Side_Plates_LR",
        "V3_4d_Track_Wheel_Rings_LR",
        "V3_5a_Upper_Arms_LR",
        "V3_5b_Shoulder_Caps_LR",
        "V3_5c_Forearms_LR",
    }

    for name, shp in shells.items():
        valid = shp.isValid()
        n_solids = len(shp.Solids)
        exp_solids = 2 if name in pair_parts else 1
        tx, ty, tz = _tight_bbox(shp)
        vol_cm3 = shp.Volume / 1000.0
        print(f"  [SHAPE] {name:24s} valid={valid} solids={n_solids}/{exp_solids} vol={vol_cm3:6.2f} cm^3 size=({tx:5.1f}x{ty:5.1f}x{tz:5.1f} mm)")
        if not valid or shp.Volume <= 0:
            failures.append(f"INVALID SOLID: {name}")
        if n_solids != exp_solids:
            failures.append(f"SOLID ISLAND COUNT: {name} has {n_solids} solids (expected {exp_solids})")

    # 1. Hardware-vs-Hardware Non-Overlap Check
    hw_items = list(hw_mockups.items())
    for i in range(len(hw_items)):
        for j in range(i + 1, len(hw_items)):
            n1, (s1, _) = hw_items[i]
            n2, (s2, _) = hw_items[j]
            ov = s1.common(s2).Volume
            if ov > 1e-3:
                failures.append(f"HW-VS-HW OVERLAP: {n1} x {n2} vol={ov:.2f} mm^3")

    # 2. Static Hardware Interference Against ALL Shells
    all_bodies = list(shells.items())
    for hw_name, (hw_sh, zone) in hw_mockups.items():
        bad = False
        for sh_name, sh_obj in all_bodies:
            ov = sh_obj.common(hw_sh)
            if ov.Volume > 1e-3:
                ob = ov.BoundBox
                failures.append(
                    f"STATIC INTERFERENCE: {hw_name} x {sh_name} vol={ov.Volume:.2f} mm^3 "
                    f"at X[{ob.XMin:.1f},{ob.XMax:.1f}] Y[{ob.YMin:.1f},{ob.YMax:.1f}] Z[{ob.ZMin:.1f},{ob.ZMax:.1f}]"
                )
                bad = True
        if not bad:
            print(f"  [STATIC FIT]   {hw_name:22s} -> 0.000 mm^3 collision across all {len(all_bodies)} parts")

    # 3. Open-Back +Y Drop-In Sweep Check (Every board must drop straight in by hand without unplugging!)
    head_sh = shells["V3_1a_Head_Shell"]
    torso_sh = shells["V3_3a_Torso_Body"]
    for hw_name, (hw_sh, zone) in hw_mockups.items():
        target_name, target_sh = ("V3_1a_Head_Shell", head_sh) if zone == "head" else ("V3_3a_Torso_Body", torso_sh)
        y_exit = 35.0 if zone == "head" else 50.0
        bb = hw_sh.BoundBox
        if hw_name == "HW_Top_Switch":
            s = dd["sw"]
            y_start = s["cy"] - s["bd"] * 0.5
            sw_b = make_box_c(0.0, 0.5 * (y_start + y_exit), s["bot_z"] + (s["bh"] + 1.6) * 0.5, s["bw"], y_exit - y_start, s["bh"] + 1.6)
            sw_l = make_box_c(-3.55, 0.5 * (y_start + y_exit), s["bot_z"] - s["leg_z"] * 0.5, 1.0, y_exit - y_start, s["leg_z"])
            sw_r = make_box_c(+3.55, 0.5 * (y_start + y_exit), s["bot_z"] - s["leg_z"] * 0.5, 1.0, y_exit - y_start, s["leg_z"])
            sweep = fuse_all([sw_b, sw_l, sw_r])
        elif hw_name == "HW_Speaker_SUNVOICE":
            k = dd["spk"]
            sq_s = make_box_c(0.0, 0.5 * (k["y_front"] + y_exit), k["cz"], k["fw"], y_exit - k["y_front"], k["fh"])
            mg_s = make_cyl_y(0.0, 0.5 * (k["y_front"] + k["d"] - 17.5 + y_exit), k["cz"], k["md"] * 0.5, y_exit - (k["y_front"] + k["d"] - 17.5))
            cp_s = make_box_c(-17.5, 0.5 * (-5.2 + y_exit), 56.5, k["coupler_w"], y_exit - (-5.2), 8.0)
            sweep = fuse_all([sq_s, mg_s, cp_s])
        elif hw_name == "HW_ESP32_S3":
            e = dd["esp"]
            pcb_s = make_box_c(0.0, 0.5 * ((e["y_back"] - e["h"]) + y_exit), e["z_top"] - 1.0, e["w"], y_exit - (e["y_back"] - e["h"]), 2.0)
            plg_s = make_box_c(0.0, 0.5 * ((e["y_back"] - e["h"]) + y_exit), e["z_top"] - 2.0 - (e["plug_h"] - 2.0) * 0.5, e["w"] - 1.2, y_exit - (e["y_back"] - e["h"]), e["plug_h"] - 2.0)
            sweep = fuse_all([pcb_s, plg_s])
        else:
            sweep = make_box_c(
                0.5 * (bb.XMin + bb.XMax),
                0.5 * (bb.YMin + y_exit),
                0.5 * (bb.ZMin + bb.ZMax),
                bb.XLength,
                y_exit - bb.YMin,
                bb.ZLength,
            )
        ov_p = target_sh.common(sweep)
        if ov_p.Volume > 1e-3:
            ob = ov_p.BoundBox
            failures.append(
                f"DROP-IN BLOCKED: {hw_name} -> {target_name} vol={ov_p.Volume:.2f} mm^3 "
                f"at X[{ob.XMin:.1f},{ob.XMax:.1f}] Y[{ob.YMin:.1f},{ob.YMax:.1f}] Z[{ob.ZMin:.1f},{ob.ZMax:.1f}]"
            )
        else:
            print(f"  [DROP-IN OK]   {hw_name:22s} sweeps cleanly out +Y from {target_name} (0.000 mm^3)")

    # 4. Shell-to-Shell Interlocking Pair Checks (0.000 mm^3 overlap)
    shell_pairs = [
        ("V3_1a_Head_Shell", shells["V3_1a_Head_Shell"], "V3_1b_Head_Back_Lid", shells["V3_1b_Head_Back_Lid"]),
        ("V3_1a_Head_Shell", shells["V3_1a_Head_Shell"], "V3_1c_Top_Button_Cap", shells["V3_1c_Top_Button_Cap"]),
        ("V3_1a_Head_Shell", shells["V3_1a_Head_Shell"], "V3_1d_Visor_Bezel", shells["V3_1d_Visor_Bezel"]),
        ("V3_1a_Head_Shell", shells["V3_1a_Head_Shell"], "V3_1e_Ear_Caps_LR", shells["V3_1e_Ear_Caps_LR"]),
        ("V3_1b_Head_Back_Lid", shells["V3_1b_Head_Back_Lid"], "V3_1c_Top_Button_Cap", shells["V3_1c_Top_Button_Cap"]),
        ("V3_1a_Head_Shell", shells["V3_1a_Head_Shell"], "V3_2_Neck_Collar", shells["V3_2_Neck_Collar"]),
        ("V3_3a_Torso_Body", shells["V3_3a_Torso_Body"], "V3_2_Neck_Collar", shells["V3_2_Neck_Collar"]),
        ("V3_3a_Torso_Body", shells["V3_3a_Torso_Body"], "V3_3b_Torso_Back_Hatch", shells["V3_3b_Torso_Back_Hatch"]),
        ("V3_3a_Torso_Body", shells["V3_3a_Torso_Body"], "V3_4a_Leg_Columns_LR", shells["V3_4a_Leg_Columns_LR"]),
        ("V3_3b_Torso_Back_Hatch", shells["V3_3b_Torso_Back_Hatch"], "V3_4a_Leg_Columns_LR", shells["V3_4a_Leg_Columns_LR"]),
        ("V3_4a_Leg_Columns_LR", shells["V3_4a_Leg_Columns_LR"], "V3_4b_Track_Pods_LR", shells["V3_4b_Track_Pods_LR"]),
        ("V3_4b_Track_Pods_LR", shells["V3_4b_Track_Pods_LR"], "V3_4c_Track_Side_Plates_LR", shells["V3_4c_Track_Side_Plates_LR"]),
        ("V3_4b_Track_Pods_LR", shells["V3_4b_Track_Pods_LR"], "V3_4d_Track_Wheel_Rings_LR", shells["V3_4d_Track_Wheel_Rings_LR"]),
        ("V3_4c_Track_Side_Plates_LR", shells["V3_4c_Track_Side_Plates_LR"], "V3_4d_Track_Wheel_Rings_LR", shells["V3_4d_Track_Wheel_Rings_LR"]),
        ("V3_3a_Torso_Body", shells["V3_3a_Torso_Body"], "V3_4b_Track_Pods_LR", shells["V3_4b_Track_Pods_LR"]),
        ("V3_3a_Torso_Body", shells["V3_3a_Torso_Body"], "V3_5a_Upper_Arms_LR", shells["V3_5a_Upper_Arms_LR"]),
        ("V3_5a_Upper_Arms_LR", shells["V3_5a_Upper_Arms_LR"], "V3_5b_Shoulder_Caps_LR", shells["V3_5b_Shoulder_Caps_LR"]),
        ("V3_5a_Upper_Arms_LR", shells["V3_5a_Upper_Arms_LR"], "V3_5c_Forearms_LR", shells["V3_5c_Forearms_LR"]),
        ("V3_3a_Torso_Body", shells["V3_3a_Torso_Body"], "V3_5c_Forearms_LR", shells["V3_5c_Forearms_LR"]),
        ("V3_4b_Track_Pods_LR", shells["V3_4b_Track_Pods_LR"], "V3_5c_Forearms_LR", shells["V3_5c_Forearms_LR"]),
    ]
    for a_n, a_s, b_n, b_s in shell_pairs:
        ov_s = a_s.common(b_s)
        if ov_s.Volume > 1e-3:
            ob = ov_s.BoundBox
            failures.append(
                f"SHELL COLLISION: {a_n} x {b_n} vol={ov_s.Volume:.2f} mm^3 "
                f"at X[{ob.XMin:.1f},{ob.XMax:.1f}] Y[{ob.YMin:.1f},{ob.YMax:.1f}] Z[{ob.ZMin:.1f},{ob.ZMax:.1f}]"
            )
        else:
            print(f"  [SHELL FIT]    {a_n:22s} <-> {b_n:22s} (0.000 mm^3)")

    # 5. Separation Audits (Speaker Magnet vs ESP32-S3 & 3V3 Hub vs GND Hub Isolation)
    spk_mag_zmax = dd["spk"]["cz"] + dd["spk"]["md"] * 0.5  # 91.6
    esp_pcb_zmin = dd["esp"]["z_top"] - 2.0  # 124.0
    esp_plug_zmin = dd["esp"]["z_top"] - dd["esp"]["plug_h"]  # 106.5
    mag_sep = esp_pcb_zmin - spk_mag_zmax
    plug_above_spk = esp_plug_zmin - (dd["spk"]["cz"] + dd["spk"]["fh"] * 0.5)
    hub_sep = (dd["hub"]["zg"] - dd["hub"]["l"] * 0.5) - (dd["hub"]["z3"] + dd["hub"]["l"] * 0.5)
    print(f"  [ISOLATION]    Speaker Magnet->ESP32 PCB = {mag_sep:.1f} mm | Plugs->Spk Flange = {plug_above_spk:.1f} mm | 3V3<->GND Hubs = {hub_sep:.1f} mm")
    if mag_sep < 25.0:
        failures.append(f"LOW MAGNETIC SEPARATION: {mag_sep:.1f} mm < 25.0 mm")
    if plug_above_spk < 8.0:
        failures.append(f"LOW PLUG LOFT ABOVE SPEAKER: {plug_above_spk:.1f} mm < 8.0 mm")
    if hub_sep < 6.0:
        failures.append(f"LOW 3V3-GND HUB ISOLATION: {hub_sep:.1f} mm < 6.0 mm")

    # 6. 3D Wire-Routing Slack Audit (204.0 mm Main Harness, 131.6 mm Speaker Lead)
    def path_len(pts):
        return sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))

    disp_hdr = (0.0, dd["disp"]["y_front"] + dd["disp"]["plug"], dd["disp"]["pcb_cz"] - 10.0)
    sw_pins = (0.0, dd["sw"]["cy"], dd["sw"]["bot_z"] - dd["sw"]["leg_z"])
    mic_pins = (dd["mic"]["cx_pcb"] - dd["mic"]["plug"], dd["mic"]["cy"], dd["mic"]["cz"])
    neck_in = (0.0, 2.0, dd["neck"]["z1"])
    neck_out = (0.0, 2.0, dd["neck"]["z0"])
    esp_plug = (0.0, 4.0, dd["esp"]["z_top"] - dd["esp"]["plug_h"] + 2.0)
    amp_pins = (dd["amp"]["cx"] + 6.0, dd["amp"]["cy"], dd["amp"]["cz"])
    amp_screw = (dd["amp"]["cx"] + 6.0, dd["amp"]["cy"] - 6.0, dd["amp"]["cz"] - 6.0)
    spk_term = (-14.0, -4.0, dd["spk"]["cz"] - 8.0)
    hub3_pins = (dd["hub"]["cx"] - 8.0, dd["hub"]["cy"] - 4.0, dd["hub"]["z3"])
    hubg_pins = (dd["hub"]["cx"] - 8.0, dd["hub"]["cy"] - 4.0, dd["hub"]["zg"])

    avail_main = dd["esp"]["harness_len"]
    avail_spk = dd["spk"]["wire_len"]
    routes = [
        ("Display -> ESP32", [disp_hdr, neck_in, neck_out, esp_plug], avail_main),
        ("Display -> GND Hub", [disp_hdr, neck_in, neck_out, (14.0, 8.0, 102.0), hubg_pins], avail_main),
        ("Top Switch -> ESP32", [sw_pins, (0.0, 2.0, 185.0), neck_in, neck_out, esp_plug], avail_main),
        ("Top Switch -> GND", [sw_pins, (0.0, 2.0, 185.0), neck_in, neck_out, (14.0, 8.0, 102.0), hubg_pins], avail_main),
        ("INMP441 Mic -> ESP32", [mic_pins, (10.0, 2.0, 155.0), neck_in, neck_out, esp_plug], avail_main),
        ("INMP441 Mic -> 3V3 Hub", [mic_pins, (10.0, 2.0, 155.0), neck_in, neck_out, (18.0, 10.0, 95.0), hub3_pins], avail_main),
        ("Speaker -> Amp (JST)", [spk_term, (-24.5, -4.0, 63.0), amp_screw], avail_spk),
        ("Amp -> ESP32", [amp_pins, (-16.0, 14.0, 98.0), esp_plug], avail_main),
        ("ESP32 -> 3V3 Hub", [esp_plug, (18.0, 12.0, 98.0), hub3_pins], avail_main),
    ]
    for label, pts, avail in routes:
        L = path_len(pts)
        slack = avail - L
        print(f"  [WIRE ROUTE]   {label:24s}: routed={L:5.1f} mm / avail={avail:5.1f} mm -> slack = +{slack:5.1f} mm")
        if slack < 40.0:
            failures.append(f"LOW WIRE SLACK: {label} slack={slack:.1f} mm < 40.0 mm")

    if failures:
        for msg in failures:
            print("  [FAIL]", msg)
        raise AssertionError("\n".join(failures))


# ---------------------------------------------------------------------------
# Spreadsheet + Document Builder + STEP Export
# ---------------------------------------------------------------------------

def populate_params_spreadsheet(doc, cfg: dict) -> None:
    sheet = doc.addObject("Spreadsheet::Sheet", "Params")
    sheet.set("A1", "Parameter")
    sheet.set("B1", "Value_mm")
    sheet.set("C1", "Category")
    rows = [
        ("wall_thickness", cfg["wall_thickness"], "General"),
        ("clearance_slip", cfg["clearance_slip"], "General"),
        ("joint_clearance", cfg["joint_clearance"], "General"),
        ("head_width", cfg["head"]["width"], "Head"),
        ("head_depth", cfg["head"]["depth"], "Head"),
        ("head_height", cfg["head"]["height"], "Head"),
        ("disp_pcb_w", cfg["display_gmt130"]["pcb_w"], "Display"),
        ("disp_pcb_h", cfg["display_gmt130"]["pcb_h"], "Display"),
        ("disp_window_w", cfg["display_gmt130"]["window_opening_w"], "Display"),
        ("mic_pcb_d", cfg["mic_inmp441"]["pcb_diameter"], "Mic"),
        ("torso_width_bot", cfg["torso"]["width_bottom"], "Torso"),
        ("torso_width_top", cfg["torso"]["width_top"], "Torso"),
        ("torso_depth", cfg["torso"]["depth"], "Torso"),
        ("torso_height", cfg["torso"]["height"], "Torso"),
        ("spk_flange_w", cfg["speaker_sunvoice_3740"]["flange_w"], "Speaker"),
        ("spk_magnet_d", cfg["speaker_sunvoice_3740"]["magnet_d"], "Speaker"),
        ("esp32_pcb_w", cfg["esp32_s3"]["pcb_w"], "ESP32"),
        ("esp32_pcb_h", cfg["esp32_s3"]["pcb_h"], "ESP32"),
        ("hub_length", cfg["power_hubs_6pin"]["length"], "Hubs"),
        ("hub_width", cfg["power_hubs_6pin"]["width"], "Hubs"),
    ]
    for idx, (k, v, cat) in enumerate(rows, start=2):
        sheet.set(f"A{idx}", k)
        sheet.set(f"B{idx}", str(v))
        sheet.setAlias(f"B{idx}", k)
        sheet.set(f"C{idx}", cat)


def main():
    with open(MEAS_PATH, "r", encoding="utf-8") as fp:
        cfg = json.load(fp)

    dd = build_design_data(cfg)
    hw_mockups = build_hardware_envelopes(dd)

    head_shell, head_back_lid, top_button_cap, visor_bezel, ear_caps_lr = build_head_assembly(dd)
    neck_collar = build_neck_collar(dd)
    torso_body, torso_hatch = build_torso_assembly(dd)
    legs_pair, tracks_pair, track_plates_pair, track_rings_pair, upper_arms_pair, shcaps_pair, forearms_pair = build_limbs_and_tracks(dd)

    shells = {
        "V3_1a_Head_Shell": head_shell,
        "V3_1b_Head_Back_Lid": head_back_lid,
        "V3_1c_Top_Button_Cap": top_button_cap,
        "V3_1d_Visor_Bezel": visor_bezel,
        "V3_1e_Ear_Caps_LR": ear_caps_lr,
        "V3_2_Neck_Collar": neck_collar,
        "V3_3a_Torso_Body": torso_body,
        "V3_3b_Torso_Back_Hatch": torso_hatch,
        "V3_4a_Leg_Columns_LR": legs_pair,
        "V3_4b_Track_Pods_LR": tracks_pair,
        "V3_4c_Track_Side_Plates_LR": track_plates_pair,
        "V3_4d_Track_Wheel_Rings_LR": track_rings_pair,
        "V3_5a_Upper_Arms_LR": upper_arms_pair,
        "V3_5b_Shoulder_Caps_LR": shcaps_pair,
        "V3_5c_Forearms_LR": forearms_pair,
    }

    verify_all(shells, hw_mockups, dd)

    doc = App.newDocument("RoboV3FDM")
    populate_params_spreadsheet(doc, cfg)

    shells_grp = doc.addObject("App::DocumentObjectGroup", "Printable_Shells")
    for name, shape in shells.items():
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = shape
        shells_grp.addObject(obj)

    hw_grp = doc.addObject("App::DocumentObjectGroup", "Hardware_Envelopes")
    for name, (shape, _) in hw_mockups.items():
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = shape
        hw_grp.addObject(obj)

    doc.recompute()
    doc.saveAs(FCSTD_PATH)
    print(f"\nSaved native FreeCAD project -> {FCSTD_PATH}")

    os.makedirs(STEP_DIR, exist_ok=True)
    for old_f in os.listdir(STEP_DIR):
        if old_f.endswith(".step") and old_f[:-5] not in shells:
            os.remove(os.path.join(STEP_DIR, old_f))
    for name, shape in shells.items():
        final_p = os.path.join(STEP_DIR, f"{name}.step")
        tmp_p = os.path.join(STEP_DIR, f"{name}.{os.getpid()}.tmpstep")
        last_err = None
        for _attempt in range(5):
            try:
                if os.path.exists(tmp_p):
                    os.remove(tmp_p)
                shape.exportStep(tmp_p)
                os.replace(tmp_p, final_p)
                last_err = None
                break
            except Exception as ex:  # transient Windows file lock (AV / indexer / parallel run)
                last_err = ex
                time.sleep(0.6)
        if last_err is not None:
            raise RuntimeError(f"STEP export failed after 5 attempts: {final_p} ({last_err})")
    print(f"Exported {len(shells)} B-Rep .STEP files -> {STEP_DIR}")


if not globals().get("_V3_BUILD_DONE"):
    _V3_BUILD_DONE = True
    main()
