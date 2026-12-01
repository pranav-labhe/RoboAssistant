#!/usr/bin/env python3
"""
Native Parametric B-Rep FreeCAD CAD Generator for Toy V2 Clamshell
==================================================================
Builds `toy_v2_clamshell.FCStd` (editable source CAD project) + clean `.STEP` backups
from `measurements.json` using FreeCAD 1.1 OpenCASCADE (`Part` + `Spreadsheet`).

Design improvements in V2:
  - Front/Back split clamshells (Y = 0 seam) for Head & Torso (full two-hand open drop-in)
  - Tool-less cantilever snap beams (11 x 1.5 mm flex arms) + 4 alignment pins per clamshell
  - Zero rigid crush ribs; true open slip-fit clearances (+1.0 mm) on every cavity
  - Corrected GMT130-V1.0 vertical offset so 24.4 x 24.4 mm glass centers cleanly in the visor
  - Full Ø45.2 mm magnet & 52.8 x 52.8 x 34.0 mm SUNVOICE 3740 speaker clearance
  - Complete 10-part matching B-Rep set: Head (2), Torso (2), Arms, Thighs, Feet, Visor Bezel, Top Button Cap, and Test-Fit Gauge Plate
  - Automated static, Y-axis drop-in, single-solid-island, switch-floor, and full shell-vs-shell verification (0.000 mm^3 overlap)

Run via FreeCADCmd:
  FreeCADCmd.exe c:\\Robo\\cad\\v2_freecad\\build_toy_fcstd.py
"""

from __future__ import annotations

import json
import math
import os
import sys

import FreeCAD as App
import Part

HERE = os.path.dirname(os.path.abspath(globals().get("__file__", r"c:\Robo\cad\v2_freecad\build_toy_fcstd.py")))
MEAS_PATH = os.path.join(HERE, "measurements.json")
FCSTD_PATH = os.path.join(HERE, "toy_v2_clamshell.FCStd")
STEP_DIR = os.path.join(HERE, "step")


# ---------------------------------------------------------------------------
# B-Rep Primitive Helpers
# ---------------------------------------------------------------------------

def make_ellipsoid(rx: float, ry: float, rz: float, center=(0.0, 0.0, 0.0)) -> Part.Shape:
    m = App.Matrix()
    m.A11 = float(rx)
    m.A22 = float(ry)
    m.A33 = float(rz)
    s = Part.makeSphere(1.0).transformGeometry(m)
    s.translate(App.Vector(float(center[0]), float(center[1]), float(center[2])))
    return s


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


def make_round_rect_face_xz(cx: float, y: float, cz: float, sx: float, sz: float, r: float) -> Part.Face:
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
    wire = Part.Wire(edges)
    return Part.Face(wire)


def make_round_prism_y(cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, r: float) -> Part.Shape:
    face = make_round_rect_face_xz(cx, cy - sy * 0.5, cz, sx, sz, r)
    return face.extrude(App.Vector(0.0, float(sy), 0.0))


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
# Cantilever Snap-Clip + Alignment Pin Seam Helper (Option 1B)
# ---------------------------------------------------------------------------

def ellipsoid_wall_x(rx: float, rz: float, cz: float, z: float, y: float = 0.0, ry: float = 100.0) -> float:
    """Compute outer X coordinate on an ellipsoid shell at given (y, z)."""
    term = 1.0 - ((float(z) - float(cz)) / float(rz)) ** 2 - (float(y) / float(ry)) ** 2
    return float(rx) * math.sqrt(max(0.05, term))


def add_clamshell_joints(
    front_shell: Part.Shape,
    back_shell: Part.Shape,
    pin_locs: list[tuple[int, float]],
    snap_locs: list[tuple[int, float]],
    jcfg: dict,
    bounds_mask_front: Part.Shape,
    bounds_mask_back: Part.Shape,
    rx: float,
    ry: float,
    rz: float,
    cz: float,
    w_wall: float,
) -> tuple[Part.Shape, Part.Shape]:
    """Add wall-anchored alignment pins (Front -> Back) and flexible cantilever snap-hooks (Back -> Front)."""
    pin_d = float(jcfg["align_pin_d"])
    hole_d = float(jcfg["align_hole_d"])
    pin_l = float(jcfg["align_pin_len"])

    beam_l = float(jcfg["snap_beam_len"])
    beam_t = float(jcfg["snap_beam_thick"])
    beam_w = float(jcfg["snap_beam_width"])
    undercut = float(jcfg["snap_hook_undercut"])

    f_adds, b_adds, b_cuts, f_cuts = [], [], [], []

    for side, z in pin_locs:
        x_out = ellipsoid_wall_x(rx, rz, cz, z)
        x_pin_abs = x_out - w_wall - 2.2
        x_pin = side * x_pin_abs

        # Front pin boss + bridge fused solidly to the curved ellipsoid wall, clipped strictly to Y <= 0
        boss_cyl = make_cyl_y(x_pin, -3.5, z, pin_d * 0.5 + 1.8, 7.0)
        bridge_w = w_wall + 5.0
        bridge_cx = side * (x_out - w_wall * 0.5 + 0.5)
        boss_bridge = make_box_c(bridge_cx, -3.5, z, bridge_w, 7.0, pin_d + 3.6)
        boss_front = fuse_all([boss_cyl, boss_bridge]).common(bounds_mask_front)
        pin = make_cyl_y(x_pin, pin_l * 0.5 - 0.5, z, pin_d * 0.5, pin_l + 1.0)
        f_adds.append(fuse_all([boss_front, pin]))

        # Back receiver boss + bridge fused solidly to back wall, clipped to Y >= 0, then drilled
        rcv_cyl = make_cyl_y(x_pin, 4.0, z, hole_d * 0.5 + 2.0, 8.0)
        rcv_bridge = make_box_c(bridge_cx, 4.0, z, bridge_w, 8.0, hole_d + 4.0)
        rcv_back = fuse_all([rcv_cyl, rcv_bridge]).common(bounds_mask_back)
        b_adds.append(rcv_back)
        b_cuts.append(make_cyl_y(x_pin, pin_l * 0.5 + 0.5, z, hole_d * 0.5, pin_l + 2.5))

    for side, z in snap_locs:
        x_out_0 = ellipsoid_wall_x(rx, rz, cz, z, y=0.0, ry=ry)
        z_pole_edge = z + (1.0 if z >= cz else -1.0) * (beam_w * 0.5 + 1.0)
        x_out_tip = ellipsoid_wall_x(rx, rz, cz, z_pole_edge, y=-beam_l, ry=ry)
        x_ref = x_out_tip - w_wall

        # Cantilever flex arm on Back shell (beam centered 2.2 mm inward from worst-case pole-edge inner wall)
        x_beam_abs = x_ref - 2.2
        x_beam = side * x_beam_abs
        arm_y_min = -9.5
        arm_y_max = 3.0
        arm = make_box_c(x_beam, 0.5 * (arm_y_min + arm_y_max), z, beam_t, arm_y_max - arm_y_min, beam_w)

        # Anchor inside Back shell (Y = +0.5..+5.5, recessed 0.5 mm behind seam so it never clashes with Front!)
        anc_inner = x_beam_abs - beam_t * 0.5
        anc_outer = x_out_0 + 2.0
        anc_cx = side * 0.5 * (anc_inner + anc_outer)
        anchor_back = make_box_c(anc_cx, 3.0, z, anc_outer - anc_inner, 5.0, beam_w + 3.0).common(bounds_mask_back)

        # Outward barb at beam tip (Y = -9.5..-7.2) engaging behind Front catch ledge at Y = -6.8
        barb_cx = side * (x_beam_abs + beam_t * 0.5 + undercut * 0.5)
        barb = make_box_c(barb_cx, -8.35, z, undercut, 2.3, beam_w)
        b_adds.append(fuse_all([anchor_back, arm, barb]))

        # Front catch boss anchored to outer wall (Y = -11.5..0.0), starting +0.35 mm clear outside beam outer face
        beam_outer_abs = x_beam_abs + beam_t * 0.5  # = x_ref - 1.45
        catch_inner_abs = beam_outer_abs + 0.35     # = x_ref - 1.10
        catch_outer_abs = x_out_0 + 2.0
        catch_cx = side * 0.5 * (catch_inner_abs + catch_outer_abs)
        catch_boss = make_box_c(catch_cx, -5.75, z, catch_outer_abs - catch_inner_abs, 11.5, beam_w + 4.0).common(bounds_mask_front)
        f_adds.append(catch_boss)

        # Arm lead-in channel (Y = -9.6..+0.4) + barb latch pocket (Y = -10.5..-6.8, solid catch ledge at Y = -6.8!)
        clr_inner_abs = x_beam_abs - beam_t * 0.5 - 0.5
        clr_outer_abs = beam_outer_abs + 0.30
        arm_clear = make_box_c(
            side * 0.5 * (clr_inner_abs + clr_outer_abs),
            -4.6,
            z,
            clr_outer_abs - clr_inner_abs,
            10.0,
            beam_w + 1.0,
        )
        pkt_outer_abs = x_ref + 0.15
        pkt_cx = side * 0.5 * (clr_inner_abs + pkt_outer_abs)
        latch_pocket = make_box_c(pkt_cx, -8.65, z, pkt_outer_abs - clr_inner_abs, 3.7, beam_w + 1.4)
        f_cuts.extend([arm_clear, latch_pocket])

    if f_adds:
        front_shell = fuse_all([front_shell] + f_adds)
    if f_cuts:
        front_shell = cut_all(front_shell, f_cuts)
    if b_adds:
        back_shell = fuse_all([back_shell] + b_adds)
    if b_cuts:
        back_shell = cut_all(back_shell, b_cuts)
    return front_shell, back_shell


# ---------------------------------------------------------------------------
# Hardware Mockup Builders + Coordinates (Shared by Cutouts & Interference Check)
# ---------------------------------------------------------------------------

def build_design_data(cfg: dict) -> dict:
    w_wall = float(cfg["wall_thickness"])
    slip = float(cfg["clearance_slip"])

    # Torso parameters (roomier teardrop so Ø50mm magnet + ESP32 + 28mm wire gap fits effortlessly)
    # Increase depth cleanly so Display, Speaker Ø50mm magnet, and ESP32 have huge clearance
    torso_rx = max(float(cfg["torso"]["rx"]), 52.0)
    torso_ry = max(float(cfg["torso"]["ry"]), 54.0)
    torso_rz = max(float(cfg["torso"]["rz"]), 45.0)
    torso_cz = float(cfg["torso"]["center_z"])
    torso_z_bot = float(cfg["torso"]["bottom_clip_z"])

    head_rx = float(cfg["head"]["rx"])
    head_ry = float(cfg["head"]["ry"])
    head_rz = float(cfg["head"]["rz"])
    head_cz = float(cfg["head"]["center_z"])

    # Display GMT130-V1.0 coordinates inside Head_Front (Y <= 0)
    dcfg = cfg["display_gmt130"]
    # Active black glass is centered +1.5 mm above PCB center -> shift PCB center -1.5 mm down!
    glass_offset_on_pcb = (float(dcfg["bottom_blue_chin"]) - float(dcfg["top_blue_strip"])) * 0.5
    disp_pcb_w = float(dcfg["pcb_w"])
    disp_pcb_h = float(dcfg["pcb_h"])
    disp_stack = float(dcfg["total_thickness"])
    disp_plug_d = float(dcfg["plug_depth_behind_pcb"])
    disp_cz = head_cz - glass_offset_on_pcb
    disp_y_front = -29.5  # flush close behind oval visor; safely inside wider ry=40 corner wall (-31.2 mm)
    disp_y_back_pcb = disp_y_front + disp_stack

    # Top Switch (6.0x6.0x3.3mm body + 1.6mm button = 4.9mm; 8.1mm leg span; rests on Z=189.5 solid floor!)
    swcfg = cfg["top_switch"]
    sw_total_h = float(swcfg.get("body_plus_button_h", swcfg["body_h"]))
    sw_bot_z = head_cz + 28.5  # 189.5 -> button top at 194.4, plunger bottom at 194.7
    sw_cz = sw_bot_z + sw_total_h * 0.5

    # INMP441 Left Ear Mic (in Head_Front left cheek, open toward +Y so it drops straight in!)
    mcfg = cfg["mic_inmp441"]
    mic_d = float(mcfg["pcb_diameter"])
    mic_t = float(mcfg["pcb_thickness"])
    mic_cx = -(head_rx - w_wall - 1.5)  # against left inner dome wall
    mic_cy = -8.5  # wholly inside Head_Front (Y = -15.5..-1.5 mm), drops straight in along Y!
    mic_cz = head_cz

    # SUNVOICE 3740 Speaker in Torso_Front (Y <= 0 front frame, Ø45.2mm magnet enters Y <= +5.0mm)
    scfg = cfg["speaker_sunvoice_3740"]
    spk_fw = float(scfg["flange_w"])
    spk_fh = float(scfg["flange_h"])
    spk_ft = float(scfg["flange_thickness"])
    spk_md = float(scfg["magnet_d"])
    spk_depth_back = float(scfg["flange_to_magnet_depth"])
    spk_front_lip = float(scfg["total_depth"]) - spk_depth_back
    spk_cz = torso_cz
    spk_y_flange_front = -25.0

    # ESP32-S3 in Torso_Back (Y >= 0), dual USB-C ports facing UP toward upper-back sloped port slot!
    ecfg = cfg["esp32_s3"]
    esp_w = float(ecfg["pcb_w"])
    esp_h = float(ecfg["pcb_h"])
    esp_plug_h = float(ecfg["height_with_plugs"])
    esp_y_back_pcb = 31.5
    esp_cz = torso_cz

    # MAX98357A Amp + 3V3 Hub + GND Hub on Torso_Back left/right flanks (completely clear of pins & snaps)
    acfg = cfg["amp_max98357a"]
    hcfg = cfg["power_hubs_6pin"]

    return {
        "w_wall": w_wall,
        "slip": slip,
        "torso": {"rx": torso_rx, "ry": torso_ry, "rz": torso_rz, "cz": torso_cz, "z_bot": torso_z_bot},
        "head": {"rx": head_rx, "ry": head_ry, "rz": head_rz, "cz": head_cz},
        "disp": {
            "w": disp_pcb_w,
            "h": disp_pcb_h,
            "t": disp_stack,
            "plug_d": disp_plug_d,
            "win_w": float(dcfg["window_opening_w"]),
            "win_h": float(dcfg["window_opening_h"]),
            "cz": disp_cz,
            "win_cz": head_cz,
            "y_front": disp_y_front,
            "y_back": disp_y_back_pcb,
        },
        "sw": {
            "w": float(swcfg["leg_span_w"]),
            "body_w": float(swcfg["body_w"]),
            "d": float(swcfg["body_d"]),
            "h": sw_total_h,
            "leg_z": float(swcfg["leg_len_z"]),
            "bot_z": sw_bot_z,
            "cz": sw_cz,
            "cy": -3.2,
        },
        "mic": {
            "d": mic_d,
            "t": mic_t,
            "plug_d": float(mcfg["plug_depth_total"]),
            "cx": mic_cx,
            "cy": mic_cy,
            "cz": mic_cz,
        },
        "spk": {
            "fw": spk_fw,
            "fh": spk_fh,
            "ft": spk_ft,
            "md": spk_md,
            "back_d": spk_depth_back,
            "front_d": spk_front_lip,
            "y_front": spk_y_flange_front,
            "cz": spk_cz,
        },
        "esp": {
            "w": esp_w,
            "h": esp_h,
            "plug_h": esp_plug_h,
            "y_back": esp_y_back_pcb,
            "cz": esp_cz,
            "usbc_w": float(ecfg["usbc_port_w"]),
            "usbc_h": float(ecfg["usbc_port_h"]),
            "usbc_x": float(ecfg["usbc_offset_x"]),
        },
        "amp": {
            "w": float(acfg["pcb_w"]),
            "h": float(acfg["h_with_pins"]),
            "plug_d": float(acfg["plug_depth_total"]),
            "cx": 32.5,
            "y_back": 22.5,
            "cz": torso_cz,
        },
        "hub3": {
            "l": float(hcfg["length"]),
            "w": float(hcfg["width"]),
            "plug_h": float(hcfg["height_with_plugs"]),
            "cx": -26.5,
            "y_back": 23.5,
            "cz": torso_cz - 14.0,
        },
        "hubg": {
            "l": float(hcfg["length"]),
            "w": float(hcfg["width"]),
            "plug_h": float(hcfg["height_with_plugs"]),
            "cx": -26.5,
            "y_back": 23.5,
            "cz": torso_cz + 14.0,
        },
    }


def build_hardware_mockups(dd: dict, cfg: dict) -> dict[str, tuple[Part.Shape, str, float]]:
    """Build true-size 3D dummy models for every component (+ drop-in direction tag)."""
    hw = {}
    d = dd["disp"]
    disp_pcb = make_box_c(0.0, d["y_front"] + d["t"] * 0.5, d["cz"], d["w"], d["t"], d["h"])
    disp_plugs = make_box_c(0.0, d["y_back"] + d["plug_d"] * 0.5, d["cz"] + d["h"] * 0.5 - 4.0, 20.0, d["plug_d"], 7.5)
    hw["HW_Display_GMT130"] = (fuse_all([disp_pcb, disp_plugs]), "front", d["y_front"])

    sw = dd["sw"]
    sw_body = make_box_c(0.0, sw["cy"], sw["cz"], sw["body_w"], sw["d"], sw["h"])
    sw_leg_l = make_box_c(-3.75, sw["cy"], sw["bot_z"] - sw["leg_z"] * 0.5, 1.0, 4.0, sw["leg_z"])
    sw_leg_r = make_box_c(+3.75, sw["cy"], sw["bot_z"] - sw["leg_z"] * 0.5, 1.0, 4.0, sw["leg_z"])
    sw_wires = make_box_c(0.0, sw["cy"] + 1.0, sw["bot_z"] - 4.8, 8.0, 4.0, 4.0)
    hw["HW_Top_Switch"] = (fuse_all([sw_body, sw_leg_l, sw_leg_r, sw_wires]), "front", sw["cy"] - sw["d"] * 0.5)

    m = dd["mic"]
    mic_pcb = make_cyl_x(m["cx"] + m["t"] * 0.5, m["cy"], m["cz"], m["d"] * 0.5, m["t"])
    mic_plugs = make_box_c(m["cx"] + m["t"] + m["plug_d"] * 0.5, m["cy"], m["cz"], m["plug_d"], 11.0, 12.0)
    hw["HW_Mic_INMP441"] = (fuse_all([mic_pcb, mic_plugs]), "front", m["cy"] - m["d"] * 0.5)

    s = dd["spk"]
    spk_flange = make_box_c(0.0, s["y_front"] + s["ft"] * 0.5, s["cz"], s["fw"], s["ft"], s["fh"])
    spk_cone = make_cyl_y(0.0, s["y_front"] - s["front_d"] * 0.5, s["cz"], min(s["fw"], s["fh"]) * 0.44, s["front_d"])
    spk_mag = make_cyl_y(0.0, s["y_front"] + s["back_d"] * 0.5, s["cz"], s["md"] * 0.5, s["back_d"])
    hw["HW_Speaker_SUNVOICE"] = (fuse_all([spk_flange, spk_cone, spk_mag]), "front", s["y_front"] - s["front_d"])

    e = dd["esp"]
    esp_pcb = make_box_c(0.0, e["y_back"] - 1.0, e["cz"], e["w"], 2.0, e["h"])
    esp_plugs = make_box_c(0.0, e["y_back"] - e["plug_h"] * 0.5, e["cz"], e["w"] - 1.0, e["plug_h"], e["h"] - 4.0)
    usbc_cable_clear = make_box_c(
        0.0, e["y_back"] - 1.0, e["cz"] + e["h"] * 0.5 + 6.0, 22.0, 9.0, 12.0
    )
    hw["HW_ESP32_S3"] = (fuse_all([esp_pcb, esp_plugs, usbc_cable_clear]), "back", e["y_back"])

    a = dd["amp"]
    amp_pcb = make_box_c(a["cx"], a["y_back"] - 1.0, a["cz"], a["w"], 2.0, a["h"])
    amp_plugs = make_box_c(a["cx"], a["y_back"] - a["plug_d"] * 0.5, a["cz"], a["w"] - 2.0, a["plug_d"], a["h"] - 2.0)
    hw["HW_Amp_MAX98357A"] = (fuse_all([amp_pcb, amp_plugs]), "back", a["y_back"])

    h3 = dd["hub3"]
    hub3_box = make_box_c(h3["cx"], h3["y_back"] - h3["plug_h"] * 0.5, h3["cz"], h3["w"], h3["plug_h"], h3["l"])
    hw["HW_Hub_3V3"] = (hub3_box, "back", h3["y_back"])

    hg = dd["hubg"]
    hubg_box = make_box_c(hg["cx"], hg["y_back"] - hg["plug_h"] * 0.5, hg["cz"], hg["w"], hg["plug_h"], hg["l"])
    hw["HW_Hub_GND"] = (hubg_box, "back", hg["y_back"])

    return hw


# ---------------------------------------------------------------------------
# Head Clamshell (V2_1a_Head_Front, V2_1b_Head_Back, V2_Front_Visor_Bezel)
# ---------------------------------------------------------------------------

def build_head_clamshell(dd: dict, cfg: dict) -> tuple[Part.Shape, Part.Shape, Part.Shape]:
    w = dd["w_wall"]
    slip = dd["slip"]
    h = dd["head"]
    hc = h["cz"]
    rx, ry, rz = h["rx"], h["ry"], h["rz"]

    # Pure smooth Pixar egg head (flush cheeks — no protruding ear balls!)
    outer_dome = make_ellipsoid(rx, ry, rz, (0.0, 0.0, hc))
    ep_x = float(cfg["head"]["ear_pod_x"])
    ep_r = float(cfg["head"]["ear_pod_r"])
    if ep_r > 0.5:
        ear_l = make_ellipsoid(ep_r, ep_r, ep_r, (-ep_x, 0.0, hc))
        ear_r = make_ellipsoid(ep_r, ep_r, ep_r, (ep_x, 0.0, hc))
        outer_head = fuse_all([outer_dome, ear_l, ear_r])
    else:
        outer_head = outer_dome

    inner_dome = make_ellipsoid(rx - w, ry - w, rz - w, (0.0, 0.0, hc))
    shell_full = outer_head.cut(inner_dome)

    # Split masks at Y = 0
    front_half_box = make_box_c(0.0, -100.0, hc, 240.0, 200.0, 200.0)
    back_half_box = make_box_c(0.0, 100.0, hc, 240.0, 200.0, 200.0)

    # 1. Display Cradle (inside Head_Front, 100% open toward +Y!)
    d = dd["disp"]
    frame_w = d["w"] + slip + 5.0
    frame_h = d["h"] + slip + 5.0
    tray_y0 = -39.0
    tray_y1 = d["y_back"] + 0.6
    tray_block = make_box_c(0.0, 0.5 * (tray_y0 + tray_y1), d["cz"], frame_w, tray_y1 - tray_y0, frame_h).common(outer_head)
    shell_front_pre = shell_full.common(front_half_box)
    shell_front_pre = fuse_all([shell_front_pre, tray_block])

    # Open screen viewing window + wide cute curved oval visor pocket (68.8 x 46.8 mm, r=23.2) + open PCB pocket
    win_cut = make_round_prism_y(0.0, -35.0, d["win_cz"], d["win_w"], 28.0, d["win_h"], 2.4)
    pcb_pocket_cut = make_box_c(0.0, 0.5 * (d["y_front"] + 2.0), d["cz"], d["w"] + slip, -d["y_front"] + 2.0, d["h"] + slip)
    visor_outer_cut = make_round_prism_y(0.0, -36.5, d["win_cz"], 68.8, 16.0, 46.8, 23.2)
    visor_recess = visor_outer_cut.cut(make_ellipsoid(rx - 1.6, ry - 1.6, rz - 1.6, (0.0, 0.0, hc)))

    # 2. Top Crown Collar + Solid Switch Cradle (sleek low-profile rim, zero front red sliver)
    sw = dd["sw"]
    cap_bore = float(cfg["top_switch"]["reused_button_cap_bore_d"])
    crown_col = make_cyl_z(0.0, sw["cy"], hc + rz - 2.5, cap_bore * 0.5 + 2.2, 7.4)  # Z = 197.8 .. 205.2 (above crown_hole 197.6)
    shell_front_pre = fuse_all([shell_front_pre, crown_col.common(front_half_box)])

    # Anchored left/right pillars outside button flange (|X|=12.6..15.2) + solid switch floor
    front_mask = outer_head.common(front_half_box)
    sw_bot_z = sw["bot_z"]
    sw_top_z = sw["cz"] + sw["h"] * 0.5
    sw_pillar_l = make_box_c(-13.9, sw["cy"] - 1.0, sw_bot_z + 6.0, 2.6, 8.5, 18.0).common(front_mask)
    sw_pillar_r = make_box_c(+13.9, sw["cy"] - 1.0, sw_bot_z + 6.0, 2.6, 8.5, 18.0).common(front_mask)
    sw_floor_block = make_box_c(0.0, sw["cy"] - 0.5, sw_bot_z - 1.2, 28.0, 9.0, 2.4).common(front_mask)
    sw_guide_l = make_box_c(-5.6, sw["cy"] - 0.25, 0.5 * (sw_bot_z + sw_top_z), 2.0, 6.5, sw_top_z - sw_bot_z).common(front_mask)
    sw_guide_r = make_box_c(+5.6, sw["cy"] - 0.25, 0.5 * (sw_bot_z + sw_top_z), 2.0, 6.5, sw_top_z - sw_bot_z).common(front_mask)
    sw_front_stop = make_box_c(0.0, sw["cy"] - 4.0, 0.5 * (sw_bot_z - 2.4 + sw_top_z), 12.0, 1.0, sw_top_z - (sw_bot_z - 2.4)).common(front_mask)
    shell_front_pre = fuse_all(
        [shell_front_pre, sw_pillar_l, sw_pillar_r, sw_floor_block, sw_guide_l, sw_guide_r, sw_front_stop]
    )

    crown_hole = make_cyl_z(0.0, sw["cy"], hc + rz + 0.8, cap_bore * 0.5, 14.4)  # Z = 197.6 .. 212.0
    sw_leg_chute_l = make_box_c(-3.75, sw["cy"] + 1.0, sw_bot_z - 1.2, 1.6, 9.0, 4.5)
    sw_leg_chute_r = make_box_c(+3.75, sw["cy"] + 1.0, sw_bot_z - 1.2, 1.6, 9.0, 4.5)

    # 3. Left-Ear INMP441 U-Cradle (flush acoustic dots on smooth egg cheek, open toward +Y!)
    m = dd["mic"]
    mic_sleeve = make_cyl_x(m["cx"] + 2.2, m["cy"], m["cz"], m["d"] * 0.5 + slip * 0.5 + 2.0, 4.4).common(outer_head)
    mic_sleeve = mic_sleeve.cut(make_box_c(m["cx"] + 2.5, m["cy"] + 10.0, m["cz"], 12.0, 20.0, 30.0))
    shell_front_pre = fuse_all([shell_front_pre, mic_sleeve])

    mic_bore = make_box_c(m["cx"] + 2.5, m["cy"] + 6.0, m["cz"], 9.0, 14.0 + m["d"], m["d"] + slip + 0.6)
    ear_holes = [make_cyl_x(-(rx + 2.0), m["cy"], hc, float(cfg["head"]["ear_hole_r"]), 14.0)]
    for i in range(6):
        a = i * math.pi / 3.0
        ear_holes.append(make_cyl_x(-(rx + 2.0), m["cy"] + 3.8 * math.cos(a), hc + 3.8 * math.sin(a), float(cfg["head"]["ear_hole_r"]), 14.0))
    for i in range(12):
        a = i * math.pi / 6.0
        ear_holes.append(make_cyl_x(-(rx + 2.0), m["cy"] + 7.2 * math.cos(a), hc + 7.2 * math.sin(a), float(cfg["head"]["ear_hole_r"]), 14.0))

    # 4. Bottom Neck Bearing Ring + Socket Ring (flat inner seat at Z=125.4 for tight 0.8 mm snug neck!)
    neck_z = hc - rz + 2.0  # 120.0
    neck_bore = make_cyl_z(0.0, 0.0, neck_z, 16.2, 12.0)  # Z = 114.0 .. 126.0
    neck_bearing = make_cyl_z(0.0, 0.0, hc - rz + 6.6, 21.0, 1.6).common(outer_head)  # Z = 123.8 .. 125.4
    shell_front_pre = fuse_all([shell_front_pre, neck_bearing.common(front_half_box)])

    head_front = cut_all(
        shell_front_pre,
        [win_cut, pcb_pocket_cut, visor_recess, crown_hole, sw_leg_chute_l, sw_leg_chute_r, mic_bore, neck_bore] + ear_holes,
    )

    # Head Back (`Y >= 0`) + Crown Collar + Neck Bearing + Display Push-Pads + Switch Backstop + Mic Backstop
    shell_back_pre = fuse_all([shell_full.common(back_half_box), crown_col.common(back_half_box), neck_bearing.common(back_half_box)])
    back_y_lim = ry + 1.0
    pad_l = make_box_c(-11.6, 0.5 * (d["y_back"] + 0.3 + back_y_lim), d["cz"], 2.2, back_y_lim - (d["y_back"] + 0.3), 26.0).common(outer_head)
    pad_r = make_box_c(+11.6, 0.5 * (d["y_back"] + 0.3 + back_y_lim), d["cz"], 2.2, back_y_lim - (d["y_back"] + 0.3), 26.0).common(outer_head)
    sw_back_stop = make_box_c(0.0, 17.6, sw_bot_z + 2.3, 5.6, 34.8, 4.2).common(outer_head.common(back_half_box))
    mic_ret_finger = make_box_c(m["cx"] + 0.25, 2.2, m["cz"], 3.5, 7.5, 10.0).common(outer_head)
    mic_ret_root = make_box_c(m["cx"] - 1.8, 4.1, m["cz"], 7.6, 7.8, 10.0).common(outer_head.common(back_half_box))
    mic_retainer = fuse_all([mic_ret_finger, mic_ret_root])
    shell_back_pre = fuse_all([shell_back_pre, pad_l, pad_r, sw_back_stop, mic_retainer])
    head_back = cut_all(shell_back_pre, [neck_bore, crown_hole])

    # 5. Wall-Anchored Clamshell Alignment Pins + Cantilever Snap Clips (strictly clear of mic bay!)
    pin_locs = [(-1, hc + 29.0), (1, hc + 29.0), (-1, hc - 29.0), (1, hc - 29.0)]
    snap_locs = [(-1, hc + 18.0), (1, hc + 18.0), (-1, hc - 18.0), (1, hc - 18.0)]
    head_front, head_back = add_clamshell_joints(
        head_front,
        head_back,
        pin_locs,
        snap_locs,
        cfg["clamshell_joints"],
        outer_head.common(front_half_box),
        outer_head.common(back_half_box),
        rx,
        ry,
        rz,
        hc,
        w,
    )
    head_front = cut_all(head_front, [neck_bore, crown_hole])
    head_back = cut_all(head_back, [neck_bore, crown_hole])

    # 6. Wide Cute Oval Front Visor Bezel (68.0 x 46.0 mm, r=22.8, 2.0 mm lip + nubs) + Sleek Top Button Cap
    visor_outer = make_round_prism_y(0.0, -36.5, d["win_cz"], 68.0, 16.0, 46.0, 22.8)
    visor_shell = visor_outer.common(
        make_ellipsoid(rx + 0.5, ry + 0.5, rz + 0.5, (0.0, 0.0, hc)).cut(
            make_ellipsoid(rx - 1.5, ry - 1.5, rz - 1.5, (0.0, 0.0, hc))
        )
    )
    win_inner_rim = make_round_prism_y(0.0, -36.5, d["win_cz"], d["win_w"] - 2.6, 24.0, d["win_h"] - 2.6, 1.4)
    visor_rim = visor_shell.cut(win_inner_rim)
    visor_lip = make_round_prism_y(0.0, -36.5, d["win_cz"], d["win_w"] - 0.6, 18.0, d["win_h"] - 0.6, 2.1).common(
        make_ellipsoid(rx - 1.2, ry - 1.2, rz - 1.2, (0.0, 0.0, hc)).cut(
            make_ellipsoid(rx - 3.5, ry - 3.5, rz - 3.5, (0.0, 0.0, hc))
        )
    ).cut(win_inner_rim)
    visor_nubs = [
        make_box_c(sx * (d["win_w"] * 0.5 - 0.25), -36.5, d["win_cz"] + sz * 5.0, 0.30, 2.0, 3.0).common(
            make_ellipsoid(rx - 1.6, ry - 1.6, rz - 1.6, (0.0, 0.0, hc)).cut(
                make_ellipsoid(rx - 3.5, ry - 3.5, rz - 3.5, (0.0, 0.0, hc))
            )
        )
        for sx in (-1.0, 1.0)
        for sz in (-1.0, 1.0)
    ]
    visor_bezel = fuse_all([visor_rim, visor_lip] + visor_nubs)

    btn_top_z = hc + rz + 2.4  # 206.4 (sleek 1.2 mm above collar)
    btn_flange_cz = hc + rz - 7.5  # 196.5 -> Z = 195.8 .. 197.2 (0.71 mm clear under curved dome 197.91)
    btn_top_bot = btn_flange_cz + 0.4  # 196.9 -> 0.3 mm overlap with flange
    btn_top = make_cyl_z(0.0, sw["cy"], 0.5 * (btn_top_bot + btn_top_z), (cap_bore - 1.0) * 0.5, btn_top_z - btn_top_bot)
    btn_flange = make_cyl_z(0.0, sw["cy"], btn_flange_cz, (float(cfg["top_switch"]["reused_button_flange_d"]) - 0.2) * 0.5, 1.4)
    plunger_top_z = btn_flange_cz - 0.1
    plunger_bot_z = sw_top_z + 0.3
    btn_plunger = make_cyl_z(0.0, sw["cy"], 0.5 * (plunger_top_z + plunger_bot_z), 2.6, plunger_top_z - plunger_bot_z)
    button_cap = fuse_all([btn_top, btn_flange, btn_plunger])

    return head_front, head_back, visor_bezel, button_cap


# ---------------------------------------------------------------------------
# Torso Clamshell (V2_2a_Torso_Front, V2_2b_Torso_Back)
# ---------------------------------------------------------------------------

def build_torso_clamshell(dd: dict, cfg: dict) -> tuple[Part.Shape, Part.Shape]:
    w = dd["w_wall"]
    slip = dd["slip"]
    t = dd["torso"]
    tc = t["cz"]
    rx, ry, rz = t["rx"], t["ry"], t["rz"]
    z_bot = t["z_bot"]

    outer_ell = make_ellipsoid(rx, ry, rz, (0.0, 0.0, tc))
    clip_bot_outer = make_box_c(0.0, 0.0, z_bot - 50.0, 200.0, 200.0, 100.0)
    outer_torso = outer_ell.cut(clip_bot_outer)

    inner_ell = make_ellipsoid(rx - w, ry - w, rz - w, (0.0, 0.0, tc))
    clip_bot_inner = make_box_c(0.0, 0.0, z_bot + w - 50.0, 200.0, 200.0, 100.0)
    inner_torso = inner_ell.cut(clip_bot_inner)

    shell_full = outer_torso.cut(inner_torso)
    front_half_box = make_box_c(0.0, -100.0, tc, 240.0, 200.0, 200.0)
    back_half_box = make_box_c(0.0, 100.0, tc, 240.0, 200.0, 200.0)

    # Top Neck Collar + Retention Flange + Hollow Wire Spine (snug 0.8 mm zero-giraffe neck lock!)
    neck_top_z = 128.0
    neck_bot_z = tc + rz - 4.0
    neck_h = neck_top_z - neck_bot_z
    neck_cz = 0.5 * (neck_top_z + neck_bot_z)
    neck_outer_cyl = make_cyl_z(0.0, 0.0, neck_cz, 15.6, neck_h)
    neck_ret_flange = make_cyl_z(0.0, 0.0, 127.1, 17.8, 1.8)
    neck_inner_tunnel = make_cyl_z(0.0, 0.0, neck_cz, 11.2, neck_h + 8.0)
    shell_full = fuse_all([shell_full, neck_outer_cyl, neck_ret_flange]).cut(neck_inner_tunnel)

    # 1. Torso_Front: Speaker Cradle + 19 Grille Holes + Arm Sockets + One-Piece Hip Axles + Back-Board Push Ribs
    front_pre = shell_full.common(front_half_box)
    s = dd["spk"]
    # Acoustic tunnel walls bridging front inner dome (Y=-52) to speaker flange front (Y=-25.0)
    tunnel_outer = make_box_c(0.0, -37.0, s["cz"], s["fw"] + slip + 5.2, 29.0, s["fh"] + slip + 5.2).common(outer_torso)
    tunnel_outer = tunnel_outer.cut(make_box_c(0.0, 10.0, s["cz"], 120.0, 64.0, 120.0))  # ends at Y = -22.0
    front_pre = fuse_all([front_pre, tunnel_outer])

    # Internal -Y retaining push-ribs on Torso_Front holding ESP32, Amp, 3V3 Hub & GND Hub cleanly in Torso_Back!
    e = dd["esp"]
    a = dd["amp"]
    h3 = dd["hub3"]
    hg = dd["hubg"]
    front_t_mask = outer_torso.common(front_half_box)
    esp_push_y1 = e["y_back"] - e["plug_h"] - 0.5  # +11.5 (0.5 mm clear of ESP32 plugs!)
    esp_push_rib = make_box_c(0.0, 0.5 * (-46.0 + esp_push_y1), tc + 29.0, 8.0, esp_push_y1 + 46.0, 2.8)
    esp_push_rib = esp_push_rib.cut(make_box_c(0.0, -68.0, tc + 29.0, 20.0, 60.0, 10.0).cut(front_t_mask))
    amp_push_y1 = a["y_back"] - a["plug_d"] - 0.5  # -9.4 (wholly in Front, 0.5 mm clear of Amp!)
    amp_push_rib = make_box_c(a["cx"] + 1.5, 0.5 * (-48.0 + amp_push_y1), a["cz"], 4.0, amp_push_y1 + 48.0, 8.0).common(front_t_mask)
    hub_push_y1 = h3["y_back"] - h3["plug_h"] - 0.5  # +5.0 - 0.5 = +4.5 (0.5 mm clear of Hubs!)
    hub3_push_rib = make_box_c(-32.2, 0.5 * (-46.0 + hub_push_y1), h3["cz"], 3.6, hub_push_y1 + 46.0, 6.0)
    hub3_push_rib = hub3_push_rib.cut(make_box_c(-32.2, -65.0, h3["cz"], 12.0, 60.0, 12.0).cut(front_t_mask))
    hubg_push_rib = make_box_c(-32.2, 0.5 * (-46.0 + hub_push_y1), hg["cz"], 3.6, hub_push_y1 + 46.0, 6.0)
    hubg_push_rib = hubg_push_rib.cut(make_box_c(-32.2, -65.0, hg["cz"], 12.0, 60.0, 12.0).cut(front_t_mask))
    front_pre = fuse_all([front_pre, esp_push_rib, amp_push_rib, hub3_push_rib, hubg_push_rib])

    # Cut Ø47 mm forward sound chamber strictly inside inner_torso (NEVER detach front grille!) + open square speaker pocket
    spk_tunnel_cut = make_cyl_y(0.0, -38.0, s["cz"], 23.8, 28.0).common(inner_torso)
    spk_pocket_cut = make_box_c(0.0, -12.0, s["cz"], s["fw"] + slip, 26.0, s["fh"] + slip)  # Y = -25.0 to +1.0!

    # 19-dot Chest Speaker Grille through front wall
    grille_holes = [make_cyl_y(0.0, -(ry + 1.0), s["cz"], float(cfg["speaker_sunvoice_3740"]["grille_hole_r"]), 18.0)]
    for i in range(6):
        a_ang = i * math.pi / 3.0
        grille_holes.append(make_cyl_y(8.0 * math.cos(a_ang), -(ry + 1.0), s["cz"] + 8.0 * math.sin(a_ang), 1.25, 18.0))
    for i in range(12):
        a_ang = i * math.pi / 6.0
        grille_holes.append(make_cyl_y(16.0 * math.cos(a_ang), -(ry + 1.0), s["cz"] + 16.0 * math.sin(a_ang), 1.25, 18.0))

    # Shoulder Pivot Sockets for V2 Arms (`Ø6.2 mm` at X = ±(rx - 5.0), Z = 96.0, Y = 0)
    sh_z = float(cfg["torso"]["reused_arm_socket_z"])
    sh_d = float(cfg["torso"]["reused_arm_socket_d"])
    arm_cut_l = make_cyl_x(-(rx - 5.0), 0.0, sh_z, sh_d * 0.5, 18.0)
    arm_cut_r = make_cyl_x(+(rx - 5.0), 0.0, sh_z, sh_d * 0.5, 18.0)

    # Hip Socket Crescents (`22.4 mm` wide) + SOLID ONE-PIECE Hip Axles (`Ø6.8 mm`) integral to Torso_Front!
    hip_x = float(cfg["torso"]["reused_hip_axle_x"])
    hip_z = float(cfg["torso"]["reused_hip_axle_z"])
    hip_d = float(cfg["torso"]["reused_hip_axle_d"])
    hip_cut_l = fuse_all([make_cyl_x(-hip_x, 0.0, hip_z, 11.4, 22.4), make_box_c(-hip_x, 0.0, hip_z - 7.0, 22.4, 22.8, 14.0)])
    hip_cut_r = fuse_all([make_cyl_x(+hip_x, 0.0, hip_z, 11.4, 22.4), make_box_c(+hip_x, 0.0, hip_z - 7.0, 22.4, 22.8, 14.0)])
    hip_axle_l = make_cyl_x(-hip_x, 0.0, hip_z, hip_d * 0.5, 25.0)
    hip_axle_r = make_cyl_x(+hip_x, 0.0, hip_z, hip_d * 0.5, 25.0)
    hip_axle_clear_l = make_cyl_x(-hip_x, 0.0, hip_z, hip_d * 0.5 + 0.4, 25.4)
    hip_axle_clear_r = make_cyl_x(+hip_x, 0.0, hip_z, hip_d * 0.5 + 0.4, 25.4)

    torso_front = cut_all(
        front_pre,
        [spk_tunnel_cut, spk_pocket_cut, arm_cut_l, arm_cut_r, hip_cut_l, hip_cut_r] + grille_holes,
    )
    torso_front = fuse_all([torso_front, hip_axle_l, hip_axle_r])

    # 2. Torso_Back (`Y >= 0`): Open Drop-In Cradles + Dual Upper-Back USB-C Slot + Speaker Magnet Rear Braces!
    back_pre = shell_full.common(back_half_box)
    back_lim = ry + 1.0
    rail_len = e["h"] + slip
    esp_pocket_l = make_box_c(-(e["w"] * 0.5 + slip * 0.5 + 1.5), 0.5 * (e["y_back"] - 2.5 + back_lim), e["cz"], 3.0, back_lim - (e["y_back"] - 2.5), rail_len).common(outer_torso)
    esp_pocket_r = make_box_c(+(e["w"] * 0.5 + slip * 0.5 + 1.5), 0.5 * (e["y_back"] - 2.5 + back_lim), e["cz"], 3.0, back_lim - (e["y_back"] - 2.5), rail_len).common(outer_torso)
    esp_bot_stop_l = make_box_c(-11.0, 0.5 * (e["y_back"] - 2.0 + back_lim), e["cz"] - rail_len * 0.5 - 1.2, 6.0, back_lim - (e["y_back"] - 2.0), 2.4).common(outer_torso)
    esp_bot_stop_r = make_box_c(+11.0, 0.5 * (e["y_back"] - 2.0 + back_lim), e["cz"] - rail_len * 0.5 - 1.2, 6.0, back_lim - (e["y_back"] - 2.0), 2.4).common(outer_torso)

    # Twin +Y rear push-braces holding SUNVOICE 3740 Speaker magnet (+5.0 mm) firmly forward!
    spk_mag_back_y = s["y_front"] + s["back_d"] + 0.4  # +5.4
    spk_brace_l = make_box_c(-16.2, 0.5 * (spk_mag_back_y + back_lim), tc, 2.4, back_lim - spk_mag_back_y, 12.0).common(outer_torso)
    spk_brace_r = make_box_c(+16.2, 0.5 * (spk_mag_back_y + back_lim), tc, 2.4, back_lim - spk_mag_back_y, 12.0).common(outer_torso)

    # Flank Cradles (`MAX98357A`, `3V3 Hub`, `GND Hub`) — outer box rails anchored to back dome, OPEN toward -Y!
    amp_frame = make_box_c(a["cx"], 0.5 * (a["y_back"] - 3.0 + back_lim), a["cz"], a["w"] + slip + 3.6, back_lim - (a["y_back"] - 3.0), a["h"] + slip + 3.6).common(outer_torso)
    amp_cut = make_box_c(a["cx"], a["y_back"] - 3.0, a["cz"], a["w"] + slip, 14.0, a["h"] + slip)

    hub3_frame = make_box_c(h3["cx"], 0.5 * (h3["y_back"] - 3.5 + back_lim), h3["cz"], h3["w"] + slip + 3.6, back_lim - (h3["y_back"] - 3.5), h3["l"] + slip + 3.6).common(outer_torso)
    hub3_cut = make_box_c(h3["cx"], h3["y_back"] - 3.0, h3["cz"], h3["w"] + slip, 14.0, h3["l"] + slip)

    hubg_frame = make_box_c(hg["cx"], 0.5 * (hg["y_back"] - 3.5 + back_lim), hg["cz"], hg["w"] + slip + 3.6, back_lim - (hg["y_back"] - 3.5), hg["l"] + slip + 3.6).common(outer_torso)
    hubg_cut = make_box_c(hg["cx"], hg["y_back"] - 3.0, hg["cz"], hg["w"] + slip, 14.0, hg["l"] + slip)

    back_pre = fuse_all([
        back_pre,
        esp_pocket_l,
        esp_pocket_r,
        esp_bot_stop_l,
        esp_bot_stop_r,
        spk_brace_l,
        spk_brace_r,
        amp_frame,
        hub3_frame,
        hubg_frame,
    ])

    # Carve ESP32 pocket, flank pockets, rounded UPPER-BACK dual USB-C port slot, arm/hip sockets + axle clearances!
    esp_clear_cut = make_box_c(0.0, e["y_back"] - 2.5, e["cz"], e["w"] + slip, 9.0, rail_len)
    usbc_slot_cut = make_round_prism_z(0.0, e["y_back"] - 0.5, e["cz"] + e["h"] * 0.5 + 8.35, 25.0, 14.0, 19.5, 3.0)

    torso_back = cut_all(
        back_pre,
        [esp_clear_cut, usbc_slot_cut, amp_cut, hub3_cut, hubg_cut, arm_cut_l, arm_cut_r, hip_cut_l, hip_cut_r, hip_axle_clear_l, hip_axle_clear_r],
    )

    # 3. Wall-Anchored Torso Clamshell Alignment Pins + Cantilever Snap Clips (strictly clear of flanks, arms & hips!)
    pin_locs = [(-1, tc + 34.5), (1, tc + 34.5), (-1, tc - 32.0), (1, tc - 32.0)]
    snap_locs = [(-1, tc + 2.0), (1, tc + 2.0), (-1, tc - 22.0), (1, tc - 22.0)]
    torso_front, torso_back = add_clamshell_joints(
        torso_front,
        torso_back,
        pin_locs,
        snap_locs,
        cfg["clamshell_joints"],
        outer_torso.common(front_half_box),
        outer_torso.common(back_half_box),
        rx,
        ry,
        rz,
        tc,
        w,
    )

    return torso_front, torso_back


# ---------------------------------------------------------------------------
# Matching V2 B-Rep Limbs & Anti-Tip Feet (Arms, Thighs, Feet)
# ---------------------------------------------------------------------------

def build_limbs_and_feet(dd: dict, cfg: dict) -> tuple[Part.Shape, Part.Shape, Part.Shape]:
    t = dd["torso"]
    rx, rz, tc = t["rx"], t["rz"], t["cz"]
    sh_z = float(cfg["torso"]["reused_arm_socket_z"])
    sh_d = float(cfg["torso"]["reused_arm_socket_d"])
    hip_x = float(cfg["torso"]["reused_hip_axle_x"])
    hip_z = float(cfg["torso"]["reused_hip_axle_z"])
    hip_d = float(cfg["torso"]["reused_hip_axle_d"])
    peg_r = float(cfg["torso"]["reused_arm_peg_d"]) * 0.5
    bead_r = float(cfg["torso"]["reused_arm_bead_d"]) * 0.5

    # Exact outer shoulder X on Torso at Z = sh_z
    z_rel_sh = sh_z - tc
    x_shoulder_torso = rx * math.sqrt(max(0.1, 1.0 - (z_rel_sh / rz) ** 2))

    # 1. V2_3_Arms_Left_Right (sculpted plump bowed teardrop arms + wrist cuff grooves + mitten hand & cute thumb)
    arms_list = []
    for side in (-1.0, 1.0):
        arm_rings = [
            (56.8, 0.0, sh_z + 5.5, 3.4),
            (57.8, 0.0, sh_z + 3.5, 6.0),
            (59.4, 0.0, sh_z, 7.6),
            (63.6, -0.2, sh_z - 7.0, 8.2),
            (64.6, -0.5, sh_z - 16.0, 8.3),
            (64.0, -0.7, sh_z - 23.5, 7.5),
            (62.8, -0.8, sh_z - 28.5, 6.4),
            (62.4, -0.8, sh_z - 30.8, 5.5),
        ]
        arm_wires = [
            Part.Wire([Part.makeCircle(r, App.Vector(side * cx, cy, z))])
            for cx, cy, z, r in arm_rings
        ]
        arm_loft = Part.makeLoft(arm_wires, True, False)
        sh_cap = Part.makeSphere(3.4, App.Vector(side * 56.8, 0.0, sh_z + 5.5))
        hand_palm = make_ellipsoid(6.3, 5.7, 5.2, (side * 62.2, -0.8, sh_z - 34.5))
        hand_thumb = make_ellipsoid(2.3, 2.5, 3.2, (side * 58.5, -4.0, sh_z - 33.8))
        arm_body = fuse_all([arm_loft, sh_cap, hand_palm, hand_thumb])

        # Decorative wrist cuff grooves + subtle front/bottom mitten finger grooves
        cuff_1 = make_cyl_z(side * 62.4, -0.8, sh_z - 29.0, 8.5, 0.8).cut(make_cyl_z(side * 62.4, -0.8, sh_z - 29.0, 5.4, 1.6))
        cuff_2 = make_cyl_z(side * 62.4, -0.8, sh_z - 30.6, 8.5, 0.7).cut(make_cyl_z(side * 62.4, -0.8, sh_z - 30.6, 5.0, 1.5))
        fg1 = make_box_c(side * 61.2, -4.4, sh_z - 38.2, 0.7, 3.0, 3.6)
        fg2 = make_box_c(side * 63.4, -4.4, sh_z - 38.2, 0.7, 3.0, 3.6)
        arm_body = cut_all(arm_body, [cuff_1, cuff_2, fg1, fg2])

        # Shoulder peg spans from arm interior cleanly past torso inner wall (x_bead well inside hollow torso air!)
        x_bead = side * (x_shoulder_torso - dd["w_wall"] - 5.4)
        x_arm_anchor = side * 59.4
        peg_len = abs(x_arm_anchor - x_bead)
        peg_cx = 0.5 * (x_arm_anchor + x_bead)
        peg_shaft = make_cyl_x(peg_cx, 0.0, sh_z, peg_r, peg_len)
        peg_bead = make_cyl_x(x_bead + side * 0.8, 0.0, sh_z, bead_r, 1.6)
        split_slot = make_box_c(x_bead + side * 2.5, 0.0, sh_z, 6.0, 8.0, 1.3)
        arm_full = fuse_all([arm_body, peg_shaft, peg_bead]).cut(split_slot)
        arms_list.append(arm_full)
    arms_pair = fuse_all(arms_list)

    # 2. V2_4_Thighs_Left_Right (chubby tapered baby legs w/ rounded cuff + upward hidden hip C-clip)
    thighs_list = []
    ankle_z = 11.5
    for side in (-1.0, 1.0):
        tx = side * hip_x
        turret = make_cyl_x(tx, 0.0, hip_z, 10.4, 20.4)
        thigh_wires = [
            Part.Wire([Part.makeCircle(9.8, App.Vector(tx, 0.0, 33.5))]),
            Part.Wire([Part.makeCircle(11.8, App.Vector(tx, 0.0, 29.0))]),
            Part.Wire([Part.makeCircle(11.6, App.Vector(tx, 0.0, 20.0))]),
            Part.Wire([Part.makeCircle(10.2, App.Vector(tx, 0.0, 16.8))]),
        ]
        leg_loft = Part.makeLoft(thigh_wires, True, False)
        neck = make_cyl_z(tx, 0.0, 14.5, 4.8, 6.0)
        ankle_ball = Part.makeSphere(5.6, App.Vector(tx, 0.0, ankle_z))
        ankle_key = make_box_c(tx, 0.0, ankle_z, 12.4, 2.0, 3.0)
        thigh_solid = fuse_all([turret, leg_loft, neck, ankle_ball, ankle_key])

        hip_bore = make_cyl_x(tx, 0.0, hip_z, hip_d * 0.5 + 0.35, 25.0)
        snap_throat = make_box_c(tx, 0.0, hip_z + 6.5, 25.0, 5.6, 11.0)
        ankle_split = make_box_c(tx, 0.0, ankle_z - 2.6, 1.2, 13.0, 6.2)
        thighs_list.append(cut_all(thigh_solid, [hip_bore, snap_throat, ankle_split]))
    thighs_pair = fuse_all(thighs_list)

    # 3. V2_5_Feet_Left_Right (plump rounded pillow-bootie shoes + high ankle collar + flat anti-tip sole)
    feet_list = []
    floor_clip = make_box_c(0.0, 0.0, -50.0, 200.0, 200.0, 100.0)
    for side in (-1.0, 1.0):
        fx = side * hip_x
        toe = make_ellipsoid(13.8, 21.5, 11.2, (fx, -8.0, 5.2))
        heel = make_ellipsoid(13.0, 17.5, 11.2, (fx, 6.5, 5.2))
        collar = make_cyl_z(fx, 0.0, 12.6, 11.9, 6.8)
        foot_body = fuse_all([toe, heel, collar]).cut(floor_clip)

        sock_sphere = Part.makeSphere(6.0, App.Vector(fx, 0.0, ankle_z))
        sock_neck = make_cyl_z(fx, 0.0, 14.2, 5.2, 5.8)
        sock_key = make_box_c(fx, 0.0, ankle_z, 13.2, 2.8, 3.8)
        feet_list.append(cut_all(foot_body, [sock_sphere, sock_neck, sock_key]))
    feet_pair = fuse_all(feet_list)

    return arms_pair, thighs_pair, feet_pair


# ---------------------------------------------------------------------------
# Cheap ~₹100 Flat Test-Fit Gauge Plate (placed at X = +155 mm)
# ---------------------------------------------------------------------------

def build_test_fit_gauge(dd: dict, cfg: dict) -> Part.Shape:
    slip = dd["slip"]
    plate_cx, plate_cy, plate_t = 155.0, 0.0, 3.6
    plate_w, plate_d = 142.0, 108.0
    plate = make_round_prism_z(plate_cx, plate_cy, plate_t * 0.5, plate_w, plate_d, plate_t, 4.0)

    c_disp = make_box_c(plate_cx - 46.0, plate_cy + 18.0, plate_t * 0.5, dd["disp"]["w"] + slip, dd["disp"]["h"] + slip, 8.0)
    # 2. Top Switch cutout (8.1 x 6.0 + slip leg+body clearance)
    c_sw = make_box_c(plate_cx - 19.0, plate_cy - 24.0, plate_t * 0.5, dd["sw"]["w"] + slip, dd["sw"]["d"] + slip, 8.0)
    c_mic = make_cyl_z(plate_cx - 46.0, plate_cy - 24.0, plate_t * 0.5, (dd["mic"]["d"] + slip) * 0.5, 8.0)
    c_spk_sq = make_box_c(plate_cx + 4.0, plate_cy + 15.0, plate_t * 0.5, dd["spk"]["fw"] + slip, dd["spk"]["fh"] + slip, 8.0)
    c_esp = make_box_c(plate_cx + 50.0, plate_cy + 34.0, plate_t * 0.5, dd["esp"]["w"] + slip, 22.0, 8.0)
    c_amp = make_box_c(plate_cx + 50.0, plate_cy + 2.0, plate_t * 0.5, dd["amp"]["w"] + slip, dd["amp"]["h"] + slip, 8.0)
    c_hub = make_box_c(plate_cx + 50.0, plate_cy - 32.0, plate_t * 0.5, dd["hub3"]["w"] + slip, dd["hub3"]["l"] + slip, 8.0)
    c_arm = make_cyl_z(plate_cx + 2.0, plate_cy - 28.0, plate_t * 0.5, float(cfg["torso"]["reused_arm_socket_d"]) * 0.5, 8.0)
    hip_post = make_cyl_z(plate_cx + 20.0, plate_cy - 28.0, plate_t + 4.5, float(cfg["torso"]["reused_hip_axle_d"]) * 0.5, 9.0)

    gauge = cut_all(plate, [c_disp, c_sw, c_mic, c_spk_sq, c_esp, c_amp, c_hub, c_arm])
    gauge = fuse_all([gauge, hip_post])
    return gauge


# ---------------------------------------------------------------------------
# Automated Verification: Static Interference + Drop-In Path Clearance
# ---------------------------------------------------------------------------

def _tight_bbox(shp: Part.Shape) -> tuple[float, float, float]:
    pts = shp.tessellate(0.4)[0]
    xs = [p.x for p in pts]
    ys = [p.y for p in pts]
    zs = [p.z for p in pts]
    return max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)


def verify_all(shells: dict[str, Part.Shape], hw_mockups: dict[str, tuple[Part.Shape, str, float]], dd: dict) -> None:
    print("\n--- Automated OpenCASCADE Verification ---")
    failures = []
    pair_parts = {"V2_3_Arms_Left_Right", "V2_4_Thighs_Left_Right", "V2_5_Feet_Left_Right"}

    for name, shp in shells.items():
        valid = shp.isValid()
        n_solids = len(shp.Solids)
        exp_solids = 2 if name in pair_parts else 1
        tx, ty, tz = _tight_bbox(shp)
        vol_cm3 = shp.Volume / 1000.0
        est_g = vol_cm3 * 1.24 * 0.65  # ~15% infill + 3 walls estimate
        print(
            f"  [SHAPE] {name:24s} valid={valid} solids={n_solids}/{exp_solids} "
            f"vol={vol_cm3:6.2f} cm^3 (~{est_g:4.1f} g) size=({tx:5.1f} x {ty:5.1f} x {tz:5.1f} mm)"
        )
        assert valid and shp.Volume > 0, f"Invalid B-Rep solid: {name}"
        if n_solids != exp_solids:
            failures.append(f"SOLID ISLAND COUNT: {name} has {n_solids} solids (expected {exp_solids})")

    head_front = shells["V2_1a_Head_Front"]
    head_back = shells["V2_1b_Head_Back"]
    torso_front = shells["V2_2a_Torso_Front"]
    torso_back = shells["V2_2b_Torso_Back"]
    visor = shells["V2_Front_Visor_Bezel"]
    btn_cap = shells["V2_Top_Button_Cap"]
    all_clamshells = [
        ("V2_1a_Head_Front", head_front),
        ("V2_1b_Head_Back", head_back),
        ("V2_2a_Torso_Front", torso_front),
        ("V2_2b_Torso_Back", torso_back),
    ]

    # 0. Hardware-vs-Hardware Non-Overlap Check
    hw_items = list(hw_mockups.items())
    for i in range(len(hw_items)):
        for j in range(i + 1, len(hw_items)):
            n1, (s1, _, _) = hw_items[i]
            n2, (s2, _, _) = hw_items[j]
            ov_hw = s1.common(s2).Volume
            if ov_hw > 1e-3:
                failures.append(f"HW-VS-HW OVERLAP: {n1} x {n2} vol={ov_hw:.2f} mm^3")

    # 1. Static Overlap Check across ALL 8 hardware mockups vs ALL 4 clamshell halves
    for hw_name, (hw_shape, half_tag, _) in hw_mockups.items():
        hw_bad = False
        for sh_name, sh_shape in all_clamshells:
            ov = sh_shape.common(hw_shape)
            if ov.Volume > 1e-3:
                ob = ov.BoundBox
                failures.append(
                    f"STATIC INTERFERENCE: {hw_name} x {sh_name} vol={ov.Volume:.2f} mm^3 "
                    f"at X[{ob.XMin:.1f},{ob.XMax:.1f}] Y[{ob.YMin:.1f},{ob.YMax:.1f}] Z[{ob.ZMin:.1f},{ob.ZMax:.1f}]"
                )
                hw_bad = True
        if not hw_bad:
            print(f"  [STATIC FIT] {hw_name:22s} -> 0.000 mm^3 collision across all 4 halves")

    # 2. Drop-In Path Check (Sweep component along Y out past Y = 0 split plane!)
    # Note: For HW_ESP32_S3, sweep ONLY the PCB + plugs; for HW_Top_Switch, sweep body, twin legs & wires independently
    # so the twin leg chutes + solid center switch floor are both tested accurately.
    for hw_name, (hw_shape, half_tag, _) in hw_mockups.items():
        if "Head" in hw_name or hw_name in ("HW_Display_GMT130", "HW_Top_Switch", "HW_Mic_INMP441"):
            target_name, target_sh = ("V2_1a_Head_Front", head_front)
        else:
            target_name, target_sh = (
                ("V2_2a_Torso_Front", torso_front) if half_tag == "front" else ("V2_2b_Torso_Back", torso_back)
            )
        if hw_name == "HW_Speaker_SUNVOICE":
            s = dd["spk"]
            sq_sweep = make_box_c(0.0, 0.5 * (s["y_front"] + 8.0), s["cz"], s["fw"], 8.0 - s["y_front"], s["fh"])
            cone_sweep = make_cyl_y(0.0, 0.5 * (s["y_front"] - s["front_d"] + 8.0), s["cz"], min(s["fw"], s["fh"]) * 0.44, 8.0 - (s["y_front"] - s["front_d"]))
            sweep_shape = fuse_all([sq_sweep, cone_sweep])
        elif hw_name == "HW_ESP32_S3":
            e = dd["esp"]
            sweep_shape = make_box_c(0.0, 0.5 * (-8.0 + e["y_back"]), e["cz"], e["w"], e["y_back"] + 8.0, e["h"])
        elif hw_name == "HW_Top_Switch":
            sw = dd["sw"]
            y_end = 8.0
            y_start = sw["cy"] - sw["d"] * 0.5
            sw_b = make_box_c(0.0, 0.5 * (y_start + y_end), sw["cz"], sw["body_w"], y_end - y_start, sw["h"])
            sw_l = make_box_c(-3.75, 0.5 * (sw["cy"] - 2.0 + y_end), sw["bot_z"] - sw["leg_z"] * 0.5, 1.0, y_end - (sw["cy"] - 2.0), sw["leg_z"])
            sw_r = make_box_c(+3.75, 0.5 * (sw["cy"] - 2.0 + y_end), sw["bot_z"] - sw["leg_z"] * 0.5, 1.0, y_end - (sw["cy"] - 2.0), sw["leg_z"])
            sw_w = make_box_c(0.0, 0.5 * (sw["cy"] - 1.0 + y_end), sw["bot_z"] - 4.8, 8.0, y_end - (sw["cy"] - 1.0), 4.0)
            sweep_shape = fuse_all([sw_b, sw_l, sw_r, sw_w])
        else:
            bb = hw_shape.BoundBox
            if half_tag == "front":
                sweep_shape = make_box_c(
                    0.5 * (bb.XMin + bb.XMax),
                    0.5 * (bb.YMin + 8.0),
                    0.5 * (bb.ZMin + bb.ZMax),
                    bb.XLength,
                    8.0 - bb.YMin,
                    bb.ZLength,
                )
            else:
                sweep_shape = make_box_c(
                    0.5 * (bb.XMin + bb.XMax),
                    0.5 * (-8.0 + bb.YMax),
                    0.5 * (bb.ZMin + bb.ZMax),
                    bb.XLength,
                    bb.YMax - (-8.0),
                    bb.ZLength,
                )
        ov_path = target_sh.common(sweep_shape)
        if ov_path.Volume > 1e-3:
            ob = ov_path.BoundBox
            failures.append(
                f"DROP-IN BLOCKED: {hw_name} into {target_name} vol={ov_path.Volume:.2f} mm^3 "
                f"at X[{ob.XMin:.1f},{ob.XMax:.1f}] Y[{ob.YMin:.1f},{ob.YMax:.1f}] Z[{ob.ZMin:.1f},{ob.ZMax:.1f}]"
            )
        else:
            print(f"  [DROP-IN OK] {hw_name:22s} sweeps cleanly into {target_name} (0.000 mm^3 obstacle)")

    # 3. Full Shell-vs-Shell & Limb Joint Clearance Checks
    shell_pairs = [
        ("V2_1a_Head_Front", head_front, "V2_1b_Head_Back", head_back),
        ("V2_2a_Torso_Front", torso_front, "V2_2b_Torso_Back", torso_back),
        ("V2_1a_Head_Front", head_front, "V2_Front_Visor_Bezel", visor),
        ("V2_1b_Head_Back", head_back, "V2_Front_Visor_Bezel", visor),
        ("V2_1a_Head_Front", head_front, "V2_Top_Button_Cap", btn_cap),
        ("V2_1b_Head_Back", head_back, "V2_Top_Button_Cap", btn_cap),
        ("V2_Top_Button_Cap", btn_cap, "HW_Top_Switch", hw_mockups["HW_Top_Switch"][0]),
        ("V2_1a_Head_Front", head_front, "V2_2a_Torso_Front", torso_front),
        ("V2_1b_Head_Back", head_back, "V2_2b_Torso_Back", torso_back),
        ("V2_1a_Head_Front", head_front, "V2_2b_Torso_Back", torso_back),
        ("V2_1b_Head_Back", head_back, "V2_2a_Torso_Front", torso_front),
        ("V2_3_Arms_Left_Right", shells["V2_3_Arms_Left_Right"], "V2_2a_Torso_Front", torso_front),
        ("V2_3_Arms_Left_Right", shells["V2_3_Arms_Left_Right"], "V2_2b_Torso_Back", torso_back),
        ("V2_4_Thighs_Left_Right", shells["V2_4_Thighs_Left_Right"], "V2_2a_Torso_Front", torso_front),
        ("V2_4_Thighs_Left_Right", shells["V2_4_Thighs_Left_Right"], "V2_2b_Torso_Back", torso_back),
        ("V2_5_Feet_Left_Right", shells["V2_5_Feet_Left_Right"], "V2_4_Thighs_Left_Right", shells["V2_4_Thighs_Left_Right"]),
    ]
    for a_name, a_sh, b_name, b_sh in shell_pairs:
        ov_l = a_sh.common(b_sh)
        if ov_l.Volume > 1e-3:
            ob = ov_l.BoundBox
            failures.append(
                f"SHELL COLLISION: {a_name} x {b_name} vol={ov_l.Volume:.2f} mm^3 "
                f"at X[{ob.XMin:.1f},{ob.XMax:.1f}] Y[{ob.YMin:.1f},{ob.YMax:.1f}] Z[{ob.ZMin:.1f},{ob.ZMax:.1f}]"
            )
        else:
            print(f"  [SHELL FIT]  {a_name:22s} <-> {b_name:22s} (0.000 mm^3 interference)")

    # 4. Solid Support Floor Check Directly Beneath 6x6 Top Switch Body
    sw = dd["sw"]
    sw_floor_probe = make_box_c(0.0, sw["cy"], sw["bot_z"] - 1.2, 5.8, 5.8, 2.4)
    floor_vol = head_front.common(sw_floor_probe).Volume
    print(f"  [SW FLOOR]   Solid shelf under 6x6 switch = {floor_vol:6.2f} mm^3 (min required: 40.00 mm^3)")
    if floor_vol < 40.0:
        failures.append(f"MISSING SWITCH FLOOR: vol={floor_vol:.2f} mm^3 < 40.00 mm^3")

    if failures:
        for fmsg in failures:
            print("  [FAIL]", fmsg)
        raise AssertionError("\n".join(failures))


# ---------------------------------------------------------------------------
# Spreadsheet + Document Builder
# ---------------------------------------------------------------------------

def populate_params_spreadsheet(doc, cfg: dict) -> None:
    sheet = doc.addObject("Spreadsheet::Sheet", "Params")
    sheet.set("A1", "Parameter")
    sheet.set("B1", "Value_mm")
    sheet.set("C1", "Category")
    rows = [
        ("wall_thickness", cfg["wall_thickness"], "General"),
        ("clearance_slip", cfg["clearance_slip"], "General"),
        ("head_rx", cfg["head"]["rx"], "Head"),
        ("head_ry", cfg["head"]["ry"], "Head"),
        ("head_rz", cfg["head"]["rz"], "Head"),
        ("disp_pcb_w", cfg["display_gmt130"]["pcb_w"], "Display"),
        ("disp_pcb_h", cfg["display_gmt130"]["pcb_h"], "Display"),
        ("disp_total_thick", cfg["display_gmt130"]["total_thickness"], "Display"),
        ("disp_top_strip", cfg["display_gmt130"]["top_blue_strip"], "Display"),
        ("disp_bot_chin", cfg["display_gmt130"]["bottom_blue_chin"], "Display"),
        ("disp_window_w", cfg["display_gmt130"]["window_opening_w"], "Display"),
        ("sw_body_w", cfg["top_switch"]["body_w"], "Switch"),
        ("sw_leg_span", cfg["top_switch"]["leg_span_w"], "Switch"),
        ("reused_btn_bore_d", cfg["top_switch"]["reused_button_cap_bore_d"], "Reused_V1"),
        ("mic_pcb_d", cfg["mic_inmp441"]["pcb_diameter"], "Mic"),
        ("torso_rx", max(cfg["torso"]["rx"], 52.0), "Torso"),
        ("torso_ry", max(cfg["torso"]["ry"], 54.0), "Torso"),
        ("torso_rz", max(cfg["torso"]["rz"], 45.0), "Torso"),
        ("spk_flange_w", cfg["speaker_sunvoice_3740"]["flange_w"], "Speaker"),
        ("spk_magnet_d", cfg["speaker_sunvoice_3740"]["magnet_d"], "Speaker"),
        ("spk_total_depth", cfg["speaker_sunvoice_3740"]["total_depth"], "Speaker"),
        ("esp32_pcb_w", cfg["esp32_s3"]["pcb_w"], "ESP32"),
        ("esp32_pcb_h", cfg["esp32_s3"]["pcb_h"], "ESP32"),
        ("reused_arm_socket_d", cfg["torso"]["reused_arm_socket_d"], "Reused_V1"),
        ("reused_hip_axle_d", cfg["torso"]["reused_hip_axle_d"], "Reused_V1"),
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
    hw_mockups = build_hardware_mockups(dd, cfg)

    head_front, head_back, visor_bezel, button_cap = build_head_clamshell(dd, cfg)
    torso_front, torso_back = build_torso_clamshell(dd, cfg)
    arms_pair, thighs_pair, feet_pair = build_limbs_and_feet(dd, cfg)
    gauge_plate = build_test_fit_gauge(dd, cfg)

    shells = {
        "V2_1a_Head_Front": head_front,
        "V2_1b_Head_Back": head_back,
        "V2_2a_Torso_Front": torso_front,
        "V2_2b_Torso_Back": torso_back,
        "V2_3_Arms_Left_Right": arms_pair,
        "V2_4_Thighs_Left_Right": thighs_pair,
        "V2_5_Feet_Left_Right": feet_pair,
        "V2_Front_Visor_Bezel": visor_bezel,
        "V2_Top_Button_Cap": button_cap,
        "V2_0_TestFit_Gauge_Plate": gauge_plate,
    }

    verify_all(shells, hw_mockups, dd)

    doc = App.newDocument("ToyV2Clamshell")
    populate_params_spreadsheet(doc, cfg)

    shells_grp = doc.addObject("App::DocumentObjectGroup", "Printable_Shells")
    for name, shape in shells.items():
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = shape
        shells_grp.addObject(obj)

    hw_grp = doc.addObject("App::DocumentObjectGroup", "Hardware_Mockups")
    for name, (shape, _, _) in hw_mockups.items():
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = shape
        hw_grp.addObject(obj)

    doc.recompute()
    doc.saveAs(FCSTD_PATH)
    print(f"\nSaved native FreeCAD project -> {FCSTD_PATH}")

    os.makedirs(STEP_DIR, exist_ok=True)
    for name, shape in shells.items():
        step_p = os.path.join(STEP_DIR, f"{name}.step")
        shape.exportStep(step_p)
    print(f"Exported {len(shells)} B-Rep .STEP files -> {STEP_DIR}")


if not globals().get("_V2_FCSTD_BUILT"):
    _V2_FCSTD_BUILT = True
    main()
