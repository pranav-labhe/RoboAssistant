#!/usr/bin/env python3
"""
Native Parametric B-Rep FreeCAD CAD Generator for Toy V2 Clamshell
==================================================================
Builds `toy_v2_clamshell.FCStd` (editable source CAD project) + clean `.STEP` backups
from `measurements.json` using FreeCAD 1.1 OpenCASCADE (`Part` + `Spreadsheet`).

Design fixes over V1:
  - Front/Back split clamshells (Y = 0 seam) for Head & Torso (full two-hand open drop-in)
  - Tool-less cantilever snap beams (11 x 1.5 mm flex arms) + 4 alignment pins per shell
  - Zero rigid crush ribs; true open slip-fit clearances (+0.8 mm) on every cavity
  - Corrected GMT130-V1.0 vertical offset (-1.5 mm PCB center so glass centers cleanly)
  - Full Ø50.0 mm magnet & 52.5x52.5x35.0 mm SUNVOICE 3740 speaker clearance
  - Reuses existing printed V1 Button Cap (#3), Arms (#6), Thighs (#7), and Feet (#8)
  - Automated static + Y-axis drop-in interference verification (must be 0.000 mm^3)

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

def add_clamshell_joints(
    front_shell: Part.Shape,
    back_shell: Part.Shape,
    pin_locs: list[tuple[float, float, int]],
    snap_locs: list[tuple[float, float, int]],
    jcfg: dict,
    bounds_mask_front: Part.Shape,
    bounds_mask_back: Part.Shape,
) -> tuple[Part.Shape, Part.Shape]:
    """Add alignment pins (Front -> Back) and flexible cantilever snap-hooks (Back -> Front)."""
    pin_d = float(jcfg["align_pin_d"])
    hole_d = float(jcfg["align_hole_d"])
    pin_l = float(jcfg["align_pin_len"])

    beam_l = float(jcfg["snap_beam_len"])
    beam_t = float(jcfg["snap_beam_thick"])
    beam_w = float(jcfg["snap_beam_width"])
    undercut = float(jcfg["snap_hook_undercut"])

    f_adds, b_adds, b_cuts, f_cuts = [], [], [], []

    for x, z, side in pin_locs:
        boss = make_cyl_y(x, -3.5, z, pin_d * 0.5 + 1.8, 7.0)
        pin = make_cyl_y(x, pin_l * 0.5 - 0.5, z, pin_d * 0.5, pin_l + 1.0)
        f_adds.append(fuse_all([boss, pin]).common(bounds_mask_front if False else make_box_c(0, 0, z, 300, 300, 300)))
        rcv = make_cyl_y(x, 3.8, z, hole_d * 0.5 + 1.8, 7.6)
        b_adds.append(rcv.common(bounds_mask_back))
        b_cuts.append(make_cyl_y(x, pin_l * 0.5, z, hole_d * 0.5, pin_l + 1.5))

    for x, z, inward_sign in snap_locs:
        # Boss inside Front shell at Y = -beam_l .. 0 with clean hook catch shelf
        catch_block = make_box_c(x + inward_sign * 2.2, -beam_l * 0.5, z, 4.4, beam_l, beam_w + 3.0)
        catch_pocket = make_box_c(
            x + inward_sign * (beam_t * 0.5 + 0.4),
            -beam_l * 0.5 + 0.2,
            z,
            beam_t + undercut + 0.8,
            beam_l + 0.4,
            beam_w + 0.8,
        )
        pry_slot = make_box_c(x - inward_sign * 1.5, -1.0, z, 5.0, 2.2, 5.0)
        catch_net = catch_block.cut(catch_pocket).common(bounds_mask_front)
        f_adds.append(catch_net)
        f_cuts.append(pry_slot)

        # Cantilever flex arm rooted inside Back shell (Y = +1..+4) reaching into Front shell (-beam_l + 1.5 .. 0)
        base_anchor = make_box_c(x, 2.2, z, beam_t + 1.6, 4.4, beam_w + 2.0).common(bounds_mask_back)
        arm_y_min = -(beam_l - 1.5)
        arm_len = 2.0 - arm_y_min
        arm_cy = 0.5 * (2.0 + arm_y_min)
        arm = make_box_c(x, arm_cy, z, beam_t, arm_len, beam_w)
        # Hook barb at tip pointing outward (-inward_sign) to lock behind front catch edge
        barb = make_box_c(x - inward_sign * (beam_t * 0.5 + undercut * 0.5), arm_y_min + 1.2, z, undercut, 2.4, beam_w)
        # Catch ledge inside Front shell right behind the barb (actually barb engages front step at Y = -beam_l + 3.0)
        b_adds.append(fuse_all([base_anchor, arm, barb]))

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
    disp_y_front = -23.5  # checked mathematically: safely inside inner corner wall (-26.3 mm)
    disp_y_back_pcb = disp_y_front + disp_stack

    # Top Switch (6x6x5mm) at Crown (centered Y = 0 on split seam; Front cavity holds front half, Back holds rear)
    swcfg = cfg["top_switch"]
    sw_cz = head_cz + head_rz - w_wall - float(swcfg["body_h"]) * 0.5 - 3.5

    # INMP441 Left Ear Mic (in Head_Front left cheek, open toward +Y so it drops straight in!)
    mcfg = cfg["mic_inmp441"]
    mic_d = float(mcfg["pcb_diameter"])
    mic_t = float(mcfg["pcb_thickness"])
    mic_cx = -(head_rx - w_wall - 1.5)  # against left inner dome wall
    mic_cy = -8.5  # wholly inside Head_Front (Y = -15.5..-1.5 mm), drops straight in along Y!
    mic_cz = head_cz

    # SUNVOICE 3740 Speaker in Torso_Front (Y <= 0 front frame, Ø50mm magnet enters Y <= +6.0mm)
    scfg = cfg["speaker_sunvoice_3740"]
    spk_fw = float(scfg["flange_w"])
    spk_fh = float(scfg["flange_h"])
    spk_ft = float(scfg["flange_thickness"])
    spk_md = float(scfg["magnet_d"])
    spk_depth_back = float(scfg["flange_to_magnet_depth"])
    spk_front_lip = float(scfg["total_depth"]) - spk_depth_back
    spk_cz = torso_cz
    spk_y_flange_front = -25.0

    # ESP32-S3 in Torso_Back (Y >= 0), USB-C facing down (+7mm above inner bottom floor)
    ecfg = cfg["esp32_s3"]
    esp_w = float(ecfg["pcb_w"])
    esp_h = float(ecfg["pcb_h"])
    esp_plug_h = float(ecfg["height_with_plugs"])
    esp_y_back_pcb = 31.5
    esp_cz = torso_cz + 2.5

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
            "d": float(swcfg["body_d"]),
            "h": float(swcfg["body_h"]),
            "cz": sw_cz,
            "cy": -4.0,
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
            "h": float(acfg["pcb_h"]),
            "plug_d": float(acfg["plug_depth_total"]),
            "cx": -27.0,
            "y_back": 25.5,
            "cz": torso_cz + 7.0,
        },
        "hub3": {
            "l": float(hcfg["length"]),
            "w": float(hcfg["width"]),
            "plug_h": float(hcfg["height_with_plugs"]),
            "cx": -27.0,
            "y_back": 25.5,
            "cz": torso_cz - 11.5,
        },
        "hubg": {
            "l": float(hcfg["length"]),
            "w": float(hcfg["width"]),
            "plug_h": float(hcfg["height_with_plugs"]),
            "cx": 27.0,
            "y_back": 25.5,
            "cz": torso_cz - 5.0,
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
    sw_body = make_box_c(0.0, sw["cy"], sw["cz"], sw["w"], sw["d"], sw["h"])
    sw_plugs = make_box_c(0.0, sw["cy"], sw["cz"] - sw["h"] * 0.5 - 6.5, 6.0, 4.0, 13.0)
    hw["HW_Top_Switch"] = (fuse_all([sw_body, sw_plugs]), "front", sw["cy"] - sw["d"] * 0.5)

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
        e["usbc_x"], e["y_back"] + 6.0, e["cz"] - e["h"] * 0.5 - 3.5, e["usbc_w"] - 1.0, 14.0, 7.0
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

    outer_dome = make_ellipsoid(rx, ry, rz, (0.0, 0.0, hc))
    ep_x = float(cfg["head"]["ear_pod_x"])
    ep_r = float(cfg["head"]["ear_pod_r"])
    ear_l = make_ellipsoid(ep_r, ep_r, ep_r, (-ep_x, 0.0, hc))
    ear_r = make_ellipsoid(ep_r, ep_r, ep_r, (ep_x, 0.0, hc))
    outer_head = fuse_all([outer_dome, ear_l, ear_r])

    inner_dome = make_ellipsoid(rx - w, ry - w, rz - w, (0.0, 0.0, hc))
    shell_full = outer_head.cut(inner_dome)

    # Split masks at Y = 0
    front_half_box = make_box_c(0.0, -100.0, hc, 240.0, 200.0, 200.0)
    back_half_box = make_box_c(0.0, 100.0, hc, 240.0, 200.0, 200.0)

    # 1. Display Cradle (inside Head_Front, 100% open toward +Y!)
    d = dd["disp"]
    frame_w = d["w"] + slip + 5.0
    frame_h = d["h"] + slip + 5.0
    # Frame bridges from front inner wall (Y=-35.5) back to Y_back_pcb + 0.8
    tray_y0 = -36.5
    tray_y1 = d["y_back"] + 0.6
    tray_block = make_box_c(0.0, 0.5 * (tray_y0 + tray_y1), d["cz"], frame_w, tray_y1 - tray_y0, frame_h).common(outer_head)
    shell_front_pre = shell_full.common(front_half_box)
    shell_front_pre = fuse_all([shell_front_pre, tray_block])

    # Open screen viewing window + recessed oval visor pocket on front face + open PCB pocket from Y_front -> 0!
    win_cut = make_round_prism_y(0.0, -34.0, d["win_cz"], d["win_w"], 26.0, d["win_h"], 2.4)
    pcb_pocket_cut = make_box_c(0.0, 0.5 * (d["y_front"] + 2.0), d["cz"], d["w"] + slip, -d["y_front"] + 2.0, d["h"] + slip)
    # Also cut relief above Y_back for the top 7-pin Dupont header + full Y<=0 clearance
    visor_outer_cut = make_round_prism_y(0.0, -34.5, d["win_cz"], 58.0, 11.0, 39.0, 19.0)
    visor_recess = visor_outer_cut.cut(make_ellipsoid(rx - 1.6, ry - 1.6, rz - 1.6, (0.0, 0.0, hc)))

    # 2. Top Crown Collar + Switch Pocket (wholly inside Head_Front at cy = -4.0!)
    sw = dd["sw"]
    cap_bore = float(cfg["top_switch"]["reused_button_cap_bore_d"])
    crown_col = make_cyl_z(0.0, sw["cy"], hc + rz - 0.5, cap_bore * 0.5 + 2.4, 5.0)
    shell_front_pre = fuse_all([shell_front_pre, crown_col])
    # Solid switch shelf bridge under crown hole, wholly in Y < 0 (y = -8.5 .. 0.0)
    sw_pocket_w = sw["w"] + slip + 0.6
    sw_pocket_d = sw["d"] + slip + 0.6
    sw_bridge_outer = make_box_c(0.0, sw["cy"], sw["cz"] + 1.0, sw_pocket_w + 5.2, 9.0, sw["h"] + 5.5).common(outer_head)
    shell_front_pre = fuse_all([shell_front_pre, sw_bridge_outer])

    crown_hole = make_cyl_z(0.0, sw["cy"], hc + rz - 1.0, cap_bore * 0.5, 16.0)
    sw_slot_cut = make_box_c(0.0, sw["cy"] + 1.5, sw["cz"] - 3.5, sw_pocket_w, sw_pocket_d + 4.5, sw["h"] + 9.0)

    # 3. Left-Ear INMP441 U-Cradle (wholly inside Head_Front at cy = -8.5, open toward +Y!)
    m = dd["mic"]
    mic_sleeve = make_cyl_x(m["cx"] + 2.2, m["cy"], m["cz"], m["d"] * 0.5 + slip * 0.5 + 2.0, 4.4).common(outer_head)
    mic_sleeve = mic_sleeve.cut(make_box_c(m["cx"] + 2.5, m["cy"] + 10.0, m["cz"], 12.0, 20.0, 30.0))
    shell_front_pre = fuse_all([shell_front_pre, mic_sleeve])

    mic_bore = make_box_c(m["cx"] + 2.5, m["cy"] + 6.0, m["cz"], 9.0, 14.0 + m["d"], m["d"] + slip + 0.6)
    # Left ear 19 sound holes + right ear blind dimples
    ear_holes = [make_cyl_x(-(rx + 2.0), m["cy"], hc, float(cfg["head"]["ear_hole_r"]), 14.0)]
    for i in range(6):
        a = i * math.pi / 3.0
        ear_holes.append(make_cyl_x(-(rx + 2.0), m["cy"] + 3.8 * math.cos(a), hc + 3.8 * math.sin(a), float(cfg["head"]["ear_hole_r"]), 14.0))
    for i in range(12):
        a = i * math.pi / 6.0
        ear_holes.append(make_cyl_x(-(rx + 2.0), m["cy"] + 7.2 * math.cos(a), hc + 7.2 * math.sin(a), float(cfg["head"]["ear_hole_r"]), 14.0))

    # 4. Bottom Neck Socket Ring (Ø32.0 mm socket for Torso collar, Ø22.0 mm central wire tunnel)
    neck_z = hc - rz + 2.5
    neck_bore = make_cyl_z(0.0, 0.0, neck_z - 1.5, 16.2, 12.0)

    head_front = cut_all(
        shell_front_pre,
        [win_cut, pcb_pocket_cut, visor_recess, crown_hole, sw_slot_cut, mic_bore, neck_bore] + ear_holes,
    )

    # Head Back (`Y >= 0`) + Display Rear Soft Push-Pads (push only left/right edges X = ±12.8, avoid pins!)
    shell_back_pre = shell_full.common(back_half_box)
    pad_l = make_box_c(-12.8, 0.5 * (d["y_back"] + 34.0), d["cz"], 3.0, 34.0 - d["y_back"], 28.0).common(outer_head)
    pad_r = make_box_c(+12.8, 0.5 * (d["y_back"] + 34.0), d["cz"], 3.0, 34.0 - d["y_back"], 28.0).common(outer_head)
    pad_l = pad_l.cut(make_box_c(0.0, d["y_back"] - 20.0, d["cz"], 50.0, 40.0, 60.0))
    pad_r = pad_r.cut(make_box_c(0.0, d["y_back"] - 20.0, d["cz"], 50.0, 40.0, 60.0))
    shell_back_pre = fuse_all([shell_back_pre, pad_l, pad_r])
    head_back = cut_all(shell_back_pre, [neck_bore])

    # 5. Clamshell Alignment Pins + Cantilever Snap Clips (keep Z >= hc + 18 away from mic bay!)
    pin_locs = [(-44.0, hc - 14.0, -1), (44.0, hc - 14.0, 1), (-36.0, hc + 20.0, -1), (36.0, hc + 20.0, 1)]
    snap_locs = [(-38.0, hc + 18.0, 1), (38.0, hc + 18.0, -1), (-24.0, hc - 27.0, 1), (24.0, hc - 27.0, -1)]
    head_front, head_back = add_clamshell_joints(
        head_front,
        head_back,
        pin_locs,
        snap_locs,
        cfg["clamshell_joints"],
        outer_head.common(front_half_box),
        outer_head.common(back_half_box),
    )
    # Re-ensure neck bore stays clean after joints
    head_front = head_front.cut(neck_bore)
    head_back = head_back.cut(neck_bore)

    # 6. Separate V2 Front Visor Bezel (`2_visor_v2`, matching exact V2 curved front recess!)
    visor_outer = make_round_prism_y(0.0, -34.5, d["win_cz"], 57.2, 11.0, 38.2, 18.6)
    visor_shell = visor_outer.common(
        make_ellipsoid(rx + 0.5, ry + 0.5, rz + 0.5, (0.0, 0.0, hc)).cut(
            make_ellipsoid(rx - 1.5, ry - 1.5, rz - 1.5, (0.0, 0.0, hc))
        )
    )
    visor_bezel = visor_shell.cut(make_round_prism_y(0.0, -34.5, d["win_cz"], d["win_w"], 20.0, d["win_h"], 2.4))

    return head_front, head_back, visor_bezel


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

    # Top Neck Collar + Hollow Wire Spine (connects Torso top Z = tc + rz to Head bottom Z = 108..116)
    neck_top_z = dd["head"]["cz"] - dd["head"]["rz"] + 4.5
    neck_bot_z = tc + rz - 4.0
    neck_h = neck_top_z - neck_bot_z
    neck_cz = 0.5 * (neck_top_z + neck_bot_z)
    neck_outer_cyl = make_cyl_z(0.0, 0.0, neck_cz, 15.6, neck_h)
    neck_inner_tunnel = make_cyl_z(0.0, 0.0, neck_cz, 11.2, neck_h + 6.0)
    shell_full = fuse_all([shell_full, neck_outer_cyl]).cut(neck_inner_tunnel)

    # 1. Torso_Front: Speaker Cradle (`53.5 x 53.5 mm`, NO crush tabs!) + 19 Chest Grille Holes + Reusable Arm/Hip Mounts
    front_pre = shell_full.common(front_half_box)
    s = dd["spk"]
    # Acoustic tunnel walls bridging front inner dome (Y=-52) to speaker flange front (Y=-25.0)
    tunnel_outer = make_box_c(0.0, -37.0, s["cz"], s["fw"] + slip + 5.2, 29.0, s["fh"] + slip + 5.2).common(outer_torso)
    # Trim cradle back strictly before magnet & wholly in Front (`Y <= -22.5` for flange frame wall, open toward +Y!)
    tunnel_outer = tunnel_outer.cut(make_box_c(0.0, 10.0, s["cz"], 120.0, 64.0, 120.0))  # ends at Y = -22.0
    front_pre = fuse_all([front_pre, tunnel_outer])

    # Cut Ø47 mm forward sound chamber from Y = -51 to Y = -25.0 + cut open square speaker pocket (53.5 x 53.5 mm) from Y = -25.0 toward +Y
    spk_tunnel_cut = make_cyl_y(0.0, -38.0, s["cz"], 23.8, 28.0)
    spk_pocket_cut = make_box_c(0.0, -12.0, s["cz"], s["fw"] + slip, 26.0, s["fh"] + slip)  # Y = -25.0 to +1.0!

    # 19-dot Chest Speaker Grille through front wall
    grille_holes = [make_cyl_y(0.0, -(ry + 1.0), s["cz"], float(cfg["speaker_sunvoice_3740"]["grille_hole_r"]), 14.0)]
    for i in range(6):
        a = i * math.pi / 3.0
        grille_holes.append(make_cyl_y(8.0 * math.cos(a), -(ry + 1.0), s["cz"] + 8.0 * math.sin(a), 1.25, 14.0))
    for i in range(12):
        a = i * math.pi / 6.0
        grille_holes.append(make_cyl_y(16.0 * math.cos(a), -(ry + 1.0), s["cz"] + 16.0 * math.sin(a), 1.25, 14.0))

    # Shoulder Pivot Sockets for reusable V1 Arms (`Ø6.2 mm` at X = ±(rx - 3.5), Z = 90.0, Y = 0)
    sh_z = float(cfg["torso"]["reused_arm_socket_z"])
    sh_d = float(cfg["torso"]["reused_arm_socket_d"])
    arm_cut_l = make_cyl_x(-(rx - 3.5), 0.0, sh_z, sh_d * 0.5, 14.0)
    arm_cut_r = make_cyl_x(+(rx - 3.5), 0.0, sh_z, sh_d * 0.5, 14.0)

    # Hip Socket Crescents + Reusable V1 Hip Axles (`Ø6.8 mm` at X = ±15.5, Z = 35.5, Y = 0)
    hip_x = float(cfg["torso"]["reused_hip_axle_x"])
    hip_z = float(cfg["torso"]["reused_hip_axle_z"])
    hip_d = float(cfg["torso"]["reused_hip_axle_d"])
    hip_cut_l = fuse_all([make_cyl_x(-hip_x, 0.0, hip_z, 11.4, 15.0), make_box_c(-hip_x, 0.0, hip_z - 7.0, 15.0, 22.8, 14.0)])
    hip_cut_r = fuse_all([make_cyl_x(+hip_x, 0.0, hip_z, 11.4, 15.0), make_box_c(+hip_x, 0.0, hip_z - 7.0, 15.0, 22.8, 14.0)])
    hip_axle_l = make_cyl_x(-hip_x, 0.0, hip_z, hip_d * 0.5, 16.0)
    hip_axle_r = make_cyl_x(+hip_x, 0.0, hip_z, hip_d * 0.5, 16.0)

    torso_front = cut_all(
        front_pre,
        [spk_tunnel_cut, spk_pocket_cut, arm_cut_l, arm_cut_r, hip_cut_l, hip_cut_r] + grille_holes,
    )
    torso_front = fuse_all([torso_front, hip_axle_l.common(front_half_box), hip_axle_r.common(front_half_box)])

    # 2. Torso_Back (`Y >= 0`): Open Drop-In Cradles for ESP32-S3, Amp, 3V3 Hub, GND Hub + USB-C Cutout!
    back_pre = shell_full.common(back_half_box)
    e = dd["esp"]
    # Two outer corner rail walls (left/right, holding ESP32 PCB back at Y = +31.5, OPEN center & OPEN toward -Y!)
    rail_len = e["h"] + slip
    esp_pocket_l = make_box_c(-(e["w"] * 0.5 + slip * 0.5 + 1.5), 0.5 * (e["y_back"] - 2.5 + 54.0), e["cz"], 3.0, 54.0 - (e["y_back"] - 2.5), rail_len).common(outer_torso)
    esp_pocket_r = make_box_c(+(e["w"] * 0.5 + slip * 0.5 + 1.5), 0.5 * (e["y_back"] - 2.5 + 54.0), e["cz"], 3.0, 54.0 - (e["y_back"] - 2.5), rail_len).common(outer_torso)
    # Two bottom corner stops leaving center 14 mm open for USB-C cable!
    esp_bot_stop_l = make_box_c(-11.0, 0.5 * (e["y_back"] - 2.0 + 54.0), e["cz"] - rail_len * 0.5 - 1.2, 6.0, 54.0 - (e["y_back"] - 2.0), 2.4).common(outer_torso)
    esp_bot_stop_r = make_box_c(+11.0, 0.5 * (e["y_back"] - 2.0 + 54.0), e["cz"] - rail_len * 0.5 - 1.2, 6.0, 54.0 - (e["y_back"] - 2.0), 2.4).common(outer_torso)

    # Flank Cradles (`MAX98357A`, `3V3 Hub`, `GND Hub`) — outer box rails anchored to back dome, OPEN toward -Y!
    a = dd["amp"]
    amp_frame = make_box_c(a["cx"], 0.5 * (a["y_back"] - 3.0 + 48.0), a["cz"], a["w"] + slip + 3.6, 48.0 - (a["y_back"] - 3.0), a["h"] + slip + 3.6).common(outer_torso)
    amp_cut = make_box_c(a["cx"], a["y_back"] - 3.0, a["cz"], a["w"] + slip, 14.0, a["h"] + slip)

    h3 = dd["hub3"]
    hub3_frame = make_box_c(h3["cx"], 0.5 * (h3["y_back"] - 3.5 + 48.0), h3["cz"], h3["w"] + slip + 3.6, 48.0 - (h3["y_back"] - 3.5), h3["l"] + slip + 3.6).common(outer_torso)
    hub3_cut = make_box_c(h3["cx"], h3["y_back"] - 3.0, h3["cz"], h3["w"] + slip, 14.0, h3["l"] + slip)

    hg = dd["hubg"]
    hubg_frame = make_box_c(hg["cx"], 0.5 * (hg["y_back"] - 3.5 + 48.0), hg["cz"], hg["w"] + slip + 3.6, 48.0 - (hg["y_back"] - 3.5), hg["l"] + slip + 3.6).common(outer_torso)
    hubg_cut = make_box_c(hg["cx"], hg["y_back"] - 3.0, hg["cz"], hg["w"] + slip, 14.0, hg["l"] + slip)

    back_pre = fuse_all([back_pre, esp_pocket_l, esp_pocket_r, esp_bot_stop_l, esp_bot_stop_r, amp_frame, hub3_frame, hubg_frame])

    # Carve ESP32 pocket, flank pockets, USB-C rear port slot, arm/hip sockets
    esp_clear_cut = make_box_c(0.0, e["y_back"] - 2.5, e["cz"], e["w"] + slip, 9.0, rail_len)
    usbc_slot_cut = make_box_c(e["usbc_x"], e["y_back"] + 12.0, e["cz"] - e["h"] * 0.5 - 3.5, e["usbc_w"] + 2.0, 36.0, 9.5)

    torso_back = cut_all(
        back_pre,
        [esp_clear_cut, usbc_slot_cut, amp_cut, hub3_cut, hubg_cut, arm_cut_l, arm_cut_r, hip_cut_l, hip_cut_r],
    )
    torso_back = fuse_all([torso_back, hip_axle_l.common(back_half_box), hip_axle_r.common(back_half_box)])

    # 3. Torso Clamshell Alignment Pins + Cantilever Snap Clips (placed strictly clear of flank boards & hips!)
    pin_locs = [(-43.0, tc - 20.0, -1), (43.0, tc - 20.0, 1), (-30.0, tc + 32.0, -1), (30.0, tc + 32.0, 1)]
    snap_locs = [(-45.0, tc + 4.0, 1), (45.0, tc + 4.0, -1), (-33.0, tc - 25.0, 1), (33.0, tc - 25.0, -1)]
    torso_front, torso_back = add_clamshell_joints(
        torso_front,
        torso_back,
        pin_locs,
        snap_locs,
        cfg["clamshell_joints"],
        outer_torso.common(front_half_box),
        outer_torso.common(back_half_box),
    )

    return torso_front, torso_back


# ---------------------------------------------------------------------------
# Cheap ~₹60 Flat Test-Fit Gauge Plate (3.5 mm thick, placed at X = +145 mm)
# ---------------------------------------------------------------------------

def build_test_fit_gauge(dd: dict, cfg: dict) -> Part.Shape:
    slip = dd["slip"]
    plate_cx, plate_cy, plate_t = 148.0, 0.0, 3.6
    plate_w, plate_d = 128.0, 92.0
    plate = make_round_prism_z(plate_cx, plate_cy, plate_t * 0.5, plate_w, plate_d, plate_t, 4.0)

    # 1. GMT130 Display PCB cutout (28.8 x 40.0 mm) + 24.4x24.4 mm glass check corner step
    c_disp = make_box_c(plate_cx - 42.0, plate_cy + 16.0, plate_t * 0.5, dd["disp"]["w"] + slip, dd["disp"]["h"] + slip, 8.0)
    # 2. Top Switch cutout (6.8 x 6.8 mm)
    c_sw = make_box_c(plate_cx - 18.0, plate_cy - 22.0, plate_t * 0.5, dd["sw"]["w"] + slip + 0.6, dd["sw"]["d"] + slip + 0.6, 8.0)
    # 3. INMP441 Mic circular hole (Ø14.8 mm)
    c_mic = make_cyl_z(plate_cx - 42.0, plate_cy - 22.0, plate_t * 0.5, (dd["mic"]["d"] + slip) * 0.5, 8.0)
    # 4. SUNVOICE 3740 Speaker Square Flange cutout (53.3 x 53.3 mm) + Ø51.0 mm magnet gauge ring next to it
    c_spk_sq = make_box_c(plate_cx + 4.0, plate_cy + 13.0, plate_t * 0.5, dd["spk"]["fw"] + slip, dd["spk"]["fh"] + slip, 8.0)
    c_spk_mag = make_cyl_z(plate_cx + 4.0, plate_cy + 13.0, plate_t * 0.5, (dd["spk"]["md"] + slip) * 0.5, 8.0)
    # 5. ESP32-S3 width cutout (28.8 x 22.0 mm section test)
    c_esp = make_box_c(plate_cx + 46.0, plate_cy + 26.0, plate_t * 0.5, dd["esp"]["w"] + slip, 22.0, 8.0)
    # 6. AMP & 6-Pin Hub slots
    c_amp = make_box_c(plate_cx + 46.0, plate_cy - 2.0, plate_t * 0.5, dd["amp"]["w"] + slip, dd["amp"]["h"] + slip, 8.0)
    c_hub = make_box_c(plate_cx + 46.0, plate_cy - 24.0, plate_t * 0.5, dd["hub3"]["w"] + slip, dd["hub3"]["l"] + slip, 8.0)
    # 7. Reusable V1 Arm Socket test hole (Ø6.2 mm) + V1 Hip Axle test boss (Ø6.8 mm standing up!)
    c_arm = make_cyl_z(plate_cx + 2.0, plate_cy - 26.0, plate_t * 0.5, float(cfg["torso"]["reused_arm_socket_d"]) * 0.5, 8.0)
    hip_post = make_cyl_z(plate_cx + 18.0, plate_cy - 26.0, plate_t + 4.5, float(cfg["torso"]["reused_hip_axle_d"]) * 0.5, 9.0)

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
    for name, shp in shells.items():
        valid = shp.isValid()
        tx, ty, tz = _tight_bbox(shp)
        vol_cm3 = shp.Volume / 1000.0
        est_g = vol_cm3 * 1.24 * 0.65  # ~15% infill + 3 walls estimate
        print(
            f"  [SHAPE] {name:24s} valid={valid} vol={vol_cm3:6.2f} cm^3 (~{est_g:4.1f} g) "
            f"size=({tx:5.1f} x {ty:5.1f} x {tz:5.1f} mm)"
        )
        assert valid and shp.Volume > 0, f"Invalid B-Rep solid: {name}"

    head_front = shells["V2_1a_Head_Front"]
    head_back = shells["V2_1b_Head_Back"]
    torso_front = shells["V2_2a_Torso_Front"]
    torso_back = shells["V2_2b_Torso_Back"]
    all_clamshells = [
        ("V2_1a_Head_Front", head_front),
        ("V2_1b_Head_Back", head_back),
        ("V2_2a_Torso_Front", torso_front),
        ("V2_2b_Torso_Back", torso_back),
    ]

    failures = []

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
    # Note: For HW_ESP32_S3, sweep ONLY the PCB + plugs (excluding external USB-C cable tail which exits rear port);
    # for HW_Speaker_SUNVOICE, sweep the square flange+magnet from Y_flange (-25.0) past +Y=8 + cylindrical cone from -29.0.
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

    head_front, head_back, visor_bezel = build_head_clamshell(dd, cfg)
    torso_front, torso_back = build_torso_clamshell(dd, cfg)
    gauge_plate = build_test_fit_gauge(dd, cfg)

    shells = {
        "V2_1a_Head_Front": head_front,
        "V2_1b_Head_Back": head_back,
        "V2_2a_Torso_Front": torso_front,
        "V2_2b_Torso_Back": torso_back,
        "V2_Front_Visor_Bezel": visor_bezel,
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


if __name__ in ("__main__", "build_toy_fcstd") or "FreeCAD" in sys.executable:
    main()
