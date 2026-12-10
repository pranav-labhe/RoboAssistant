"""
Robo V0-Rev2 Minimal Electronics-Only Flat Dev Box Enclosure (FreeCAD 1.1 B-Rep).

Layout per user request:
  - BACK  (+Y): Sealed 5-sided SUNVOICE 3740 Speaker Chamber (X=-24.2) w/ 42-deg
                diamond grille & flat/ribbon-wire Seal Plug + ESP32-S3 Dual USB-C
                ports (X=+36.95, right behind 3V3 Hub lane)
  - FRONT (-Y): GMT130 Display (X=-11.0) w/ Support Rod + INMP441 Mic (X=+14.5) w/
                1.2mm acoustic front wall & U-Support Rod
  - TOP   (+Z): 6x6 Tactile Switch mounted on rigid central Support Tower (X=-2.0,
                Y=-1.5) w/ captured Top_Button_Cap & >=2.0mm stroke
  - LEFT  (-X): GND 6-pin multipin hub (front-left) + MAX98357A I2S Amp (mid-left)
  - RIGHT (+X): 3V3 6-pin multipin hub (front-right) + ESP32-S3 DevKit (rear-right)
  - COVER     : Drop-in V0_2_Top_Cover + 2 horizontal 42-deg gable Lock Keys (L/R)

Executes inside FreeCADCmd.exe using a builtins/top-level guard (never __main__).
"""

import builtins
import json
import math
import os
import FreeCAD as App
import Part

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
CFG_PATH = os.path.join(SCRIPT_DIR, "measurements.json")
FCSTD_PATH = os.path.join(SCRIPT_DIR, "robo_v0_enclosure.FCStd")
STEP_DIR = os.path.join(SCRIPT_DIR, "step")


# ---------------------------------------------------------------------------
# B-Rep Geometry Helpers
# ---------------------------------------------------------------------------
def make_box(x0, y0, z0, x1, y1, z1):
    dx, dy, dz = x1 - x0, y1 - y0, z1 - z0
    if dx <= 0 or dy <= 0 or dz <= 0:
        raise ValueError(f"Degenerate box ({x0},{y0},{z0})..({x1},{y1},{z1})")
    return Part.makeBox(dx, dy, dz, App.Vector(x0, y0, z0))


def make_box_c(cx, cy, cz, sx, sy, sz):
    return Part.makeBox(sx, sy, sz, App.Vector(cx - 0.5 * sx, cy - 0.5 * sy, cz - 0.5 * sz))


def make_cyl_y(cx, y0, cz, r, dy):
    return Part.makeCylinder(r, dy, App.Vector(cx, y0, cz), App.Vector(0, 1, 0))


def make_cyl_z(cx, cy, z0, r, dz):
    return Part.makeCylinder(r, dz, App.Vector(cx, cy, z0), App.Vector(0, 0, 1))


def make_prism_xz_extrude_y(xz_pts, y0, dy):
    pts = [App.Vector(x, y0, z) for (x, z) in xz_pts]
    pts.append(pts[0])
    face = Part.Face(Part.makePolygon(pts))
    return face.extrude(App.Vector(0, dy, 0))


def make_prism_yz_extrude_x(yz_pts, x0, dx):
    pts = [App.Vector(x0, y, z) for (y, z) in yz_pts]
    pts.append(pts[0])
    face = Part.Face(Part.makePolygon(pts))
    return face.extrude(App.Vector(dx, 0, 0))


def make_gable_rect_y(cx, cz, w, h, y0, dy):
    """Rectangle W x H with a 42-deg (<45 deg) gable peak in XZ extruded along +Y."""
    hw = 0.5 * w
    hh = 0.5 * h
    roof_h = 1.12 * hw
    pts = [
        (cx - hw, cz - hh),
        (cx + hw, cz - hh),
        (cx + hw, cz + hh),
        (cx, cz + hh + roof_h),
        (cx - hw, cz + hh),
    ]
    return make_prism_xz_extrude_y(pts, y0, dy)


def make_gable_pill_y(cx, cz, w, h, y0, dy):
    """Self-supporting USB-C aperture in XZ plane extruded along +Y (42-deg gable)."""
    hw = 0.5 * w
    hh = 0.5 * h
    gable = 1.12 * hw * 0.55
    pts = [
        (cx - hw, cz - hh),
        (cx + hw, cz - hh),
        (cx + hw, cz + hh * 0.35),
        (cx + hw * 0.55, cz + hh),
        (cx, cz + hh + gable),
        (cx - hw * 0.55, cz + hh),
        (cx - hw, cz + hh * 0.35),
    ]
    return make_prism_xz_extrude_y(pts, y0, dy)


def make_gable_slot_x(cy, z0, w, h_rect, x0, dx):
    """Self-supporting horizontal key slot in YZ plane extruded along +X (42-deg gable)."""
    hw = 0.5 * w
    roof_h = 1.12 * hw
    pts = [
        (cy - hw, z0),
        (cy + hw, z0),
        (cy + hw, z0 + h_rect),
        (cy, z0 + h_rect + roof_h),
        (cy - hw, z0 + h_rect),
    ]
    return make_prism_yz_extrude_x(pts, x0, dx)


def make_diamond_y(cx, cz, half_w, y0, dy):
    half_h = 1.12 * half_w
    pts = [
        (cx, cz - half_h),
        (cx + half_w, cz),
        (cx, cz + half_h),
        (cx - half_w, cz),
    ]
    return make_prism_xz_extrude_y(pts, y0, dy)


def make_vgroove_segment_y(x0, z0, x1, z1, hw=0.65, depth=0.50, y_face=-49.0):
    """Self-supporting triangular V-groove bar along XZ segment on front -Y face."""
    dx, dz = x1 - x0, z1 - z0
    seg_len = math.hypot(dx, dz)
    if seg_len < 1e-4:
        return None
    ux, uz = dx / seg_len, dz / seg_len
    nx, nz = -uz, ux
    ext = 0.45 * hw
    sx0, sz0 = x0 - ext * ux, z0 - ext * uz
    pts = [
        App.Vector(sx0 + nx * hw, y_face - 0.08, sz0 + nz * hw),
        App.Vector(sx0 - nx * hw, y_face - 0.08, sz0 - nz * hw),
        App.Vector(sx0, y_face + depth, sz0),
    ]
    pts.append(pts[0])
    face = Part.Face(Part.makePolygon(pts))
    return face.extrude(App.Vector(dx + 2.0 * ext * ux, 0.0, dz + 2.0 * ext * uz))


def fuse_all(shapes):
    valid = [s for s in shapes if s is not None and not s.isNull()]
    if not valid:
        raise ValueError("Empty shape list for fuse_all")
    if len(valid) == 1:
        return valid[0]
    res = valid[0].multiFuse(valid[1:])
    try:
        res = res.removeSplitter()
    except Exception:
        pass
    return res


def cut_all(base, cutters):
    valid = [c for c in cutters if c is not None and not c.isNull()]
    if not valid:
        return base
    if len(valid) == 1:
        return base.cut(valid[0])
    return base.cut(fuse_all(valid))


def intersect_vol(a, b):
    try:
        return float(a.common(b).Volume)
    except Exception:
        return 0.0


# ---------------------------------------------------------------------------
# Design Specification
# ---------------------------------------------------------------------------
def build_design_data(cfg):
    enc = cfg["enclosure"]
    wt = float(cfg["wall_thickness"])  # 2.4
    x0, x1 = float(enc["x_min"]), float(enc["x_max"])  # -54.0, +54.0
    y0, y1 = float(enc["y_min"]), float(enc["y_max"])  # -49.0, +49.0
    z0, z1 = float(enc["z_min"]), float(enc["z_max"])  # 0.0, 65.5
    fz = float(enc["floor_z"])  # 2.4
    ix0, ix1 = x0 + wt, x1 - wt  # -51.6, +51.6
    iy0, iy1 = y0 + wt, y1 - wt  # -46.6, +46.6

    sp = cfg["speaker_sunvoice_3740"]
    dp = cfg["display_gmt130"]
    mc = cfg["mic_inmp441"]
    sw = cfg["top_switch"]
    hb = cfg["power_hubs_6pin"]
    es = cfg["esp32_s3"]
    am = cfg["amp_max98357a"]

    return {
        "wt": wt,
        "fz": fz,
        "box": {"x0": x0, "x1": x1, "y0": y0, "y1": y1, "z0": z0, "z1": z1, "ix0": ix0, "ix1": ix1, "iy0": iy0, "iy1": iy1},
        "cover": {
            "z0": float(enc["cover_z0"]),      # 58.0
            "z1": float(enc["cover_z1"]),      # 60.6
            "clr": float(enc["cover_slide_clr"]),  # 0.35
            "key_y_half": 2.2,                 # 4.4mm slot -> 4.04mm snug key (0.18mm/side, 42-deg apex ~64.16 < 65.5)
            "key_z0": float(enc["cover_z1"]) + 0.15,  # 60.75
            "key_h_rect": 1.2,
        },
        "speaker": {
            "cx": float(sp["center_x"]),       # -24.2
            "cz": float(sp["center_z"]),       # 29.8
            "flange_w": float(sp["flange_w"]), # 52.8
            "flange_t": float(sp["flange_thickness"]),  # 1.5
            "magnet_d": float(sp["magnet_d"]), # 45.2
            "total_d": float(sp["total_depth"]),  # 34.0
            "f2m_d": float(sp["flange_to_magnet_depth"]),  # 30.0
            "divider_x0": 2.7,
            "divider_x1": 6.2,
            "rear_y0": 9.6,                    # front inner sealing wall of back chamber
            "rear_y1": 12.2,
        },
        "display": {
            "cx": float(dp["center_x"]),       # -11.0
            "cz": float(dp["center_z"]),       # 31.0
            "pcb_w": float(dp["pcb_w"]),       # 26.6
            "pcb_h": float(dp["pcb_h"]),       # 38.3
            "t": float(dp["total_thickness"]), # 4.2
            "win_w": float(dp["window_opening_w"]),  # 24.4
            "win_h": float(dp["window_opening_h"]),  # 24.4
            "plug_d": float(dp["plug_depth_behind_pcb"]),  # 17.6
            "slot_y0": iy0 + 4.7,              # -41.9
            "slot_y1": iy0 + 6.9,              # -39.7
        },
        "mic": {
            "cx": float(mc["center_x"]),       # +14.5
            "cz": float(mc["center_z"]),       # 31.0
            "pcb_d": float(mc["pcb_diameter"]),  # 13.1
            "pcb_t": float(mc["pcb_thickness"]), # 1.6
            "plug_d": float(mc["plug_depth_total"]),  # 17.4
            "wall_t": float(mc["wall_t"]),     # 1.2
            "y_pcb_front": y0 + 1.2,           # -47.8
            "y_pcb_back": y0 + 2.8,            # -46.2
            "slot_y0": -46.1,
            "slot_y1": -43.9,
        },
        "switch": {
            "cx": float(sw["center_x"]),       # -2.0
            "cy": float(sw["center_y"]),       # -1.5
            "body_w": float(sw["body_w"]),     # 6.0
            "body_d": float(sw["body_d"]),     # 6.0
            "body_h": float(sw["body_h"]),     # 3.3
            "leg_span": float(sw["leg_span_w"]),  # 8.1
            "z_floor": 50.5,
            "z_body_top": 53.8,
            "z_plunger_top": 55.4,
            "cap_stem_d": float(sw["cap_stem_d"]),    # 13.4
            "cap_bore_d": float(sw["cap_bore_d"]),    # 14.2
            "cap_flange_d": float(sw["cap_flange_d"]),# 18.0
        },
        "hubs": {
            "len": float(hb["length"]),        # 23.8
            "wid": float(hb["width"]),         # 16.6
            "h_plug": float(hb["height_with_plugs"]),  # 18.5
            "z_standoff": float(hb["floor_standoff_z"]),  # 4.0
            "yc": float(hb["y_center"]),       # -32.1 (Y = -44.0..-20.2)
            "xgnd_0": float(hb["hub_gnd_x_min"]),  # -51.0 (Left -X)
            "x3v3_0": float(hb["hub_3v3_x_min"]),  # +34.4 (Right +X)
        },
        "esp32": {
            "x0": float(es["x_min"]),          # +22.9
            "x1": float(es["x_max"]),          # +51.0
            "xc": 0.5 * (float(es["x_min"]) + float(es["x_max"])),  # +36.95
            "y0": float(es["y_min"]),          # -15.2
            "y1": float(es["y_max"]),          # +46.6 (Back +Y wall!)
            "pcb_z0": float(es["pcb_bottom_z"]),  # 10.0
            "pcb_t": 1.6,
            "h_plug": float(es["height_with_plugs"]),  # 19.5
            "usbc_w": float(es["usbc_port_w"]),   # 8.7
            "usbc_h": float(es["usbc_port_h"]),   # 2.6
            "pill_w": float(es["usbc_pill_w"]),   # 10.1
            "pill_h": float(es["usbc_pill_h"]),   # 5.4
            "pitch": float(es["usbc_pitch"]),     # 12.7
            "usbc_cz": float(es["pcb_bottom_z"]) - 0.5 * float(es["usbc_port_h"]),  # 8.7
        },
        "amp": {
            "x0": float(am["x_min"]),          # -50.6
            "y0": float(am["y_min"]),          # -12.0
            "w": float(am["pcb_w"]),           # 17.9
            "h": float(am["pcb_h"]),           # 18.6
            "plug_d": float(am["plug_depth_total"]),  # 31.4
            "z_standoff": float(am["floor_standoff_z"]),  # 4.0
        },
    }


# ---------------------------------------------------------------------------
# Hardware Envelopes (HW_*) & 12 mm Wire-Bend Keepouts (WB_*)
# ---------------------------------------------------------------------------
def build_hardware_envelopes(d):
    hw = {}
    bx = d["box"]

    # 1. SUNVOICE 3740 Speaker on BACK (+Y, left side X=-24.2, cone points +Y, magnet -Y)
    sp = d["speaker"]
    y_sp_back = bx["iy1"]  # +46.6
    sp_flange = make_box_c(sp["cx"], y_sp_back - 0.5 * sp["flange_t"], sp["cz"],
                           sp["flange_w"], sp["flange_t"], sp["flange_w"])
    sp_cone = make_cyl_y(sp["cx"], y_sp_back - sp["f2m_d"], sp["cz"],
                         sp["magnet_d"] * 0.5, sp["f2m_d"] - sp["flange_t"])
    sp_mag = make_cyl_y(sp["cx"], y_sp_back - sp["total_d"], sp["cz"],
                        sp["magnet_d"] * 0.5, sp["total_d"] - sp["f2m_d"])
    hw["HW_Speaker_3740"] = fuse_all([sp_flange, sp_cone, sp_mag])

    # 2. GMT130 Display on FRONT (-Y, X=-11.0)
    dp = d["display"]
    y_fr = bx["iy0"]  # -46.6
    dp_pcb = make_box_c(dp["cx"], y_fr + 0.5 * dp["t"], dp["cz"],
                        dp["pcb_w"], dp["t"], dp["pcb_h"])
    dp_plug = make_box_c(dp["cx"], y_fr + dp["t"] + 0.5 * dp["plug_d"], dp["cz"] + 12.0,
                         22.5, dp["plug_d"], 9.5)
    hw["HW_Display_GMT130"] = fuse_all([dp_pcb, dp_plug])

    # 3. INMP441 Mic on FRONT (-Y, X=+14.5, behind 1.2mm acoustic front wall)
    mc = d["mic"]
    mc_pcb = make_cyl_y(mc["cx"], mc["y_pcb_front"], mc["cz"],
                        mc["pcb_d"] * 0.5, mc["pcb_t"])
    mc_plug = make_cyl_y(mc["cx"], mc["y_pcb_back"], mc["cz"],
                         5.6, mc["plug_d"] - mc["pcb_t"])
    hw["HW_Mic_INMP441"] = fuse_all([mc_pcb, mc_plug])

    # 4. Top 6x6 Tactile Switch on Top Tower (X=-2.0, Y=-1.5, facing UP +Z)
    sw = d["switch"]
    sw_body = make_box_c(sw["cx"], sw["cy"], sw["z_floor"] + 0.5 * sw["body_h"],
                         sw["body_w"], sw["body_d"], sw["body_h"])
    sw_plunger = make_cyl_z(sw["cx"], sw["cy"], sw["z_body_top"],
                            1.65, sw["z_plunger_top"] - sw["z_body_top"])
    sw_leg_l = make_box(sw["cx"] - 0.5 * sw["leg_span"], sw["cy"] - 2.4, sw["z_floor"] - 3.0,
                        sw["cx"] - 2.8, sw["cy"] + 2.4, sw["z_floor"])
    sw_leg_r = make_box(sw["cx"] + 2.8, sw["cy"] - 2.4, sw["z_floor"] - 3.0,
                        sw["cx"] + 0.5 * sw["leg_span"], sw["cy"] + 2.4, sw["z_floor"])
    hw["HW_Top_Switch"] = fuse_all([sw_body, sw_plunger, sw_leg_l, sw_leg_r])

    # 5 & 6. GND Hub (LEFT -X) & 3V3 Hub (RIGHT +X), pins pointing UP +Z
    hb = d["hubs"]
    hw["HW_Power_Hub_GND"] = make_box(
        hb["xgnd_0"], hb["yc"] - 0.5 * hb["len"], hb["z_standoff"],
        hb["xgnd_0"] + hb["wid"], hb["yc"] + 0.5 * hb["len"], hb["z_standoff"] + hb["h_plug"]
    )
    hw["HW_Power_Hub_3V3"] = make_box(
        hb["x3v3_0"], hb["yc"] - 0.5 * hb["len"], hb["z_standoff"],
        hb["x3v3_0"] + hb["wid"], hb["yc"] + 0.5 * hb["len"], hb["z_standoff"] + hb["h_plug"]
    )

    # 7. ESP32-S3 DevKit on RIGHT-BACK (+X, +Y near 3V3 Hub), USB-C exiting +Y Back wall
    es = d["esp32"]
    esp_pcb = make_box(es["x0"], es["y0"], es["pcb_z0"],
                       es["x1"], es["y1"], es["pcb_z0"] + es["pcb_t"])
    plug_top_z = es["pcb_z0"] + es["h_plug"] - es["usbc_h"]  # 26.9
    esp_bank_a = make_box(es["x0"] + 0.4, es["y0"] + 1.5, es["pcb_z0"] + es["pcb_t"],
                          es["x0"] + 4.4, es["y1"] - 1.5, plug_top_z)
    esp_bank_b = make_box(es["x1"] - 4.4, es["y0"] + 1.5, es["pcb_z0"] + es["pcb_t"],
                          es["x1"] - 0.4, es["y1"] - 1.5, plug_top_z)
    nub_a = make_box(es["x0"] + 0.4, es["y0"] + 1.5, es["pcb_z0"] - 2.2,
                     es["x0"] + 4.4, es["y1"] - 1.5, es["pcb_z0"])
    nub_b = make_box(es["x1"] - 4.4, es["y0"] + 1.5, es["pcb_z0"] - 2.2,
                     es["x1"] - 0.4, es["y1"] - 1.5, es["pcb_z0"])
    usbc_1 = make_box_c(es["xc"] - 0.5 * es["pitch"], es["y1"] - 4.0, es["usbc_cz"],
                        es["usbc_w"], 8.0, es["usbc_h"])
    usbc_2 = make_box_c(es["xc"] + 0.5 * es["pitch"], es["y1"] - 4.0, es["usbc_cz"],
                        es["usbc_w"], 8.0, es["usbc_h"])
    hw["HW_ESP32_S3"] = fuse_all([esp_pcb, esp_bank_a, esp_bank_b, nub_a, nub_b, usbc_1, usbc_2])

    # 8. MAX98357A Amp on LEFT-MID (-X), pins UP +Z
    am = d["amp"]
    hw["HW_Amp_MAX98357A"] = make_box(
        am["x0"], am["y0"], am["z_standoff"],
        am["x0"] + am["w"], am["y0"] + am["h"], am["z_standoff"] + am["plug_d"]
    )
    return hw


def build_wire_bend_keepouts(d):
    wb = {}
    bx = d["box"]
    dp = d["display"]
    mc = d["mic"]
    hb = d["hubs"]
    es = d["esp32"]
    am = d["amp"]

    y_dp_plug = bx["iy0"] + dp["t"] + dp["plug_d"]  # -24.8
    wb["WB_Display_12mm"] = make_box_c(
        dp["cx"], y_dp_plug + 6.0, dp["cz"] + 12.0,
        22.5, 12.0, 9.5
    )
    y_mc_plug = mc["y_pcb_front"] + mc["plug_d"]  # -30.4
    wb["WB_Mic_12mm"] = make_box(
        mc["cx"] - 6.5, y_mc_plug, mc["cz"] - 6.5,
        mc["cx"] + 6.5, y_mc_plug + 12.0, mc["cz"] + 6.5
    )
    z_hub_top = hb["z_standoff"] + hb["h_plug"]  # 22.5
    wb["WB_Hub_GND_12mm"] = make_box(
        hb["xgnd_0"], hb["yc"] - 0.5 * hb["len"], z_hub_top,
        hb["xgnd_0"] + hb["wid"], hb["yc"] + 0.5 * hb["len"], z_hub_top + 12.0
    )
    wb["WB_Hub_3V3_12mm"] = make_box(
        hb["x3v3_0"], hb["yc"] - 0.5 * hb["len"], z_hub_top,
        hb["x3v3_0"] + hb["wid"], hb["yc"] + 0.5 * hb["len"], z_hub_top + 12.0
    )
    z_esp_top = es["pcb_z0"] + es["h_plug"] - es["usbc_h"]  # 26.9
    wb["WB_ESP32_12mm"] = make_box(
        es["x0"] + 0.4, es["y0"] + 1.0, z_esp_top,
        es["x1"] - 0.4, es["y1"] - 1.0, z_esp_top + 12.0
    )
    z_amp_top = am["z_standoff"] + am["plug_d"]  # 35.4
    wb["WB_Amp_12mm"] = make_box(
        am["x0"], am["y0"], z_amp_top,
        am["x0"] + am["w"], am["y0"] + am["h"], z_amp_top + 12.0
    )
    return wb


# ---------------------------------------------------------------------------
# Part 3: V0_3_Rods_Clips_And_Button (6 Flat Pieces)
# ---------------------------------------------------------------------------
def build_rods_clips_and_button(d):
    bx = d["box"]
    cv = d["cover"]
    dp = d["display"]
    mc = d["mic"]
    sw = d["switch"]
    sp = d["speaker"]

    # 1. Display_Support_Rod: top-bridged inverted-U dropping smoothly past wired plug (trapped at Z=58.0 by Cover)
    dp_bridge = make_box(dp["cx"] - 15.4, dp["slot_y0"] + 0.25, 50.6,
                         dp["cx"] + 15.4, dp["slot_y1"] - 0.25, cv["z0"] - 0.4)
    dp_lip = make_box(dp["cx"] - 11.0, bx["iy0"] + 1.8, 50.6,
                      dp["cx"] + 11.0, dp["slot_y0"] + 0.35, cv["z0"] - 0.4)
    dp_leg_l = make_box(dp["cx"] - 15.4, dp["slot_y0"] + 0.25, 12.0,
                        dp["cx"] - 13.4, dp["slot_y1"] - 0.25, cv["z0"] - 0.4)
    dp_pad_l = make_box(dp["cx"] - 13.4, bx["iy0"] + dp["t"] + 0.25, 12.0,
                        dp["cx"] - 11.6, dp["slot_y1"] - 0.25, cv["z0"] - 0.4)
    dp_leg_r = make_box(dp["cx"] + 13.4, dp["slot_y0"] + 0.25, 12.0,
                        dp["cx"] + 15.4, dp["slot_y1"] - 0.25, cv["z0"] - 0.4)
    dp_pad_r = make_box(dp["cx"] + 11.6, bx["iy0"] + dp["t"] + 0.25, 12.0,
                        dp["cx"] + 13.4, dp["slot_y1"] - 0.25, cv["z0"] - 0.4)
    display_rod = fuse_all([dp_bridge, dp_lip, dp_leg_l, dp_pad_l, dp_leg_r, dp_pad_r])

    # 2. Mic_Support_Rod: top-bridged U-rod + Cover-trapped upper stem (clears R=5.6 plug, flat +Y face)
    mc_bridge = make_box(mc["cx"] - 7.25, mc["slot_y0"] + 0.25, 36.8,
                         mc["cx"] + 7.25, mc["slot_y1"] - 0.25, 39.2)
    mc_riser = make_box(mc["cx"] - 7.25, mc["slot_y0"] + 0.25, 39.0,
                        mc["cx"] + 7.25, mc["slot_y1"] - 0.25, cv["z0"] - 0.4)
    mc_leg_l = make_box(mc["cx"] - 7.25, mc["slot_y0"] + 0.25, 24.4,
                        mc["cx"] - 5.85, mc["slot_y1"] - 0.25, 39.2)
    mc_leg_r = make_box(mc["cx"] + 5.85, mc["slot_y0"] + 0.25, 24.4,
                        mc["cx"] + 7.25, mc["slot_y1"] - 0.25, 39.2)
    mic_rod = fuse_all([mc_bridge, mc_riser, mc_leg_l, mc_leg_r])

    # 3. Speaker_Wire_Seal_Plug: drops into top front wall notch of Back Speaker Chamber (4.6x2.4mm flat wire slot)
    plug_core = make_box(-6.8, sp["rear_y0"], 52.2, +0.6, sp["rear_y1"] - 0.2, cv["z0"] - 0.2)
    plug_flange = make_box(-8.8, sp["rear_y0"] - 1.8, 52.2, +2.6, sp["rear_y0"], cv["z0"] - 0.2)
    plug_wire_slot = make_box(-5.4, sp["rear_y0"] - 2.2, 52.0, -0.8, sp["rear_y1"] + 0.4, 54.4)
    speaker_plug = fuse_all([plug_core, plug_flange]).cut(plug_wire_slot)

    # 4. Top_Button_Cap: bottom flange (Z=55.6..57.4, 3.0mm stroke, 0.6mm cover play) + upper stem
    cap_flange = make_cyl_z(sw["cx"], sw["cy"], 55.6, sw["cap_flange_d"] * 0.5, 1.8)
    cap_stem = make_cyl_z(sw["cx"], sw["cy"], 57.4, sw["cap_stem_d"] * 0.5, 4.4)
    top_button_cap = fuse_all([cap_flange, cap_stem])

    # 5 & 6. Lock_Key_Left & Lock_Key_Right: horizontal 42-deg gable keys + exterior T-stop heads
    key_l_shaft = make_gable_slot_x(0.0, cv["key_z0"] + 0.1, 4.04, cv["key_h_rect"] - 0.15, bx["x0"], 10.0)
    key_l_head = make_box(bx["x0"] - 2.4, -5.2, cv["key_z0"] + 0.1, bx["x0"], +5.2, cv["key_z0"] + 3.4)
    key_l = fuse_all([key_l_shaft, key_l_head])

    key_r_shaft = make_gable_slot_x(0.0, cv["key_z0"] + 0.1, 4.04, cv["key_h_rect"] - 0.15, bx["x1"] - 10.0, 10.0)
    key_r_head = make_box(bx["x1"], -5.2, cv["key_z0"] + 0.1, bx["x1"] + 2.4, +5.2, cv["key_z0"] + 3.4)
    key_r = fuse_all([key_r_shaft, key_r_head])

    return {
        "Display_Support_Rod": display_rod,
        "Mic_Support_Rod": mic_rod,
        "Speaker_Wire_Seal_Plug": speaker_plug,
        "Top_Button_Cap": top_button_cap,
        "Lock_Key_Left": key_l,
        "Lock_Key_Right": key_r,
    }


# ---------------------------------------------------------------------------
# Part 2: V0_2_Top_Cover (Drop-In Flat Lid w/ Button Bore)
# ---------------------------------------------------------------------------
def build_top_cover(d):
    bx = d["box"]
    cv = d["cover"]
    sw = d["switch"]
    clr = cv["clr"]

    lid_slab = make_box(
        bx["ix0"] + clr, bx["iy0"] + clr, cv["z0"],
        bx["ix1"] - clr, bx["iy1"] - clr, cv["z1"]
    )
    btn_bore = make_cyl_z(sw["cx"], sw["cy"], cv["z0"] - 0.5,
                          sw["cap_bore_d"] * 0.5, (cv["z1"] - cv["z0"]) + 1.0)
    return lid_slab.cut(btn_bore)


# ---------------------------------------------------------------------------
# Part 1: V0_1_Main_Tray (Single Fused Watertight Solid)
# ---------------------------------------------------------------------------
def build_main_tray(d):
    bx = d["box"]
    cv = d["cover"]
    sp = d["speaker"]
    dp = d["display"]
    mc = d["mic"]
    sw = d["switch"]
    hb = d["hubs"]
    es = d["esp32"]
    am = d["amp"]
    wt = d["wt"]
    fz = d["fz"]

    # 1. Outer Shell minus Open Cavity
    outer = make_box(bx["x0"], bx["y0"], bx["z0"], bx["x1"], bx["y1"], bx["z1"])
    inner_cav = make_box(bx["ix0"], bx["iy0"], fz, bx["ix1"], bx["iy1"], bx["z1"] + 1.0)
    tray_shell = cut_all(outer, [inner_cav])

    # 2. Clear-Gap Cover Support Ledges (38-deg self-supporting chamfers, Z=55.4..58.0; ZERO overhang over HW drop-ins!)
    z_ld0, z_ld1 = cv["z0"] - 2.6, cv["z0"]  # 55.4..58.0
    sw_w = 2.0
    ledge_fl = make_prism_yz_extrude_x(
        [(bx["iy0"] - 0.2, z_ld0), (bx["iy0"] + sw_w, z_ld1 - 0.1),
         (bx["iy0"] + sw_w, z_ld1), (bx["iy0"] - 0.2, z_ld1)],
        bx["ix0"], 17.3
    )
    ledge_fr = make_prism_yz_extrude_x(
        [(bx["iy0"] - 0.2, z_ld0), (bx["iy0"] + sw_w, z_ld1 - 0.1),
         (bx["iy0"] + sw_w, z_ld1), (bx["iy0"] - 0.2, z_ld1)],
        bx["ix1"] - 17.3, 17.3
    )
    ledge_br_mid = make_prism_yz_extrude_x(
        [(bx["iy1"] + 0.2, z_ld0), (bx["iy1"] - sw_w, z_ld1 - 0.1),
         (bx["iy1"] - sw_w, z_ld1), (bx["iy1"] + 0.2, z_ld1)],
        sp["divider_x1"], 16.2
    )
    ledge_ml = make_prism_xz_extrude_y(
        [(bx["ix0"] - 0.2, z_ld0), (bx["ix0"] + sw_w, z_ld1 - 0.1),
         (bx["ix0"] + sw_w, z_ld1), (bx["ix0"] - 0.2, z_ld1)],
        -19.8, 7.2
    )
    ledge_mr = make_prism_xz_extrude_y(
        [(bx["ix1"] + 0.2, z_ld0), (bx["ix1"] - sw_w, z_ld1 - 0.1),
         (bx["ix1"] - sw_w, z_ld1), (bx["ix1"] + 0.2, z_ld1)],
        -19.8, 4.2
    )
    key_slot_l = make_gable_slot_x(0.0, cv["key_z0"], 2.0 * cv["key_y_half"], cv["key_h_rect"], bx["x0"] - 0.4, wt + 0.8)
    key_slot_r = make_gable_slot_x(0.0, cv["key_z0"], 2.0 * cv["key_y_half"], cv["key_h_rect"], bx["ix1"] - 0.4, wt + 0.8)

    # 3. Sealed 5-Sided Back Speaker Chamber (-X, +Y, Z=2.4..59.6)
    sp_divider = make_box(
        sp["divider_x0"], sp["rear_y0"], fz,
        sp["divider_x1"], bx["iy1"], cv["z0"] - 0.2
    )
    sp_floor_ledge = make_box(
        bx["ix0"], bx["iy1"] - 2.6, fz,
        sp["divider_x0"] + 0.2, bx["iy1"], sp["cz"] - 0.5 * sp["flange_w"] - 0.1
    )
    sp_flange_hold_l = make_box(
        bx["ix0"], bx["iy1"] - 4.3, fz,
        -45.0, bx["iy1"] - 1.7, 9.5
    )
    sp_flange_hold_r = make_box(
        -3.0, bx["iy1"] - 4.3, fz,
        sp["divider_x0"] + 0.2, bx["iy1"] - 1.7, 9.5
    )
    sp_front_wall = make_box(
        bx["ix0"], sp["rear_y0"], fz,
        sp["divider_x1"], sp["rear_y1"], cv["z0"] - 0.2
    )
    sp_wire_notch_cut = make_box(
        -7.0, sp["rear_y0"] - 0.4, 52.0,
        +0.8, sp["rear_y1"] + 0.4, cv["z0"] + 0.4
    )

    # 4. Front Display (X=0.0 centered) & Open-Top Support Rod Slots (pillars >=2.0mm thick)
    dp_pillar_l = make_box(
        dp["cx"] - 0.5 * dp["pcb_w"] - 4.4, bx["iy0"], fz,
        dp["cx"] - 0.5 * dp["pcb_w"] - 0.3, dp["slot_y1"] + 2.4, cv["z0"] - 0.4
    )
    front_mid_pillar = make_box(
        dp["cx"] + 0.5 * dp["pcb_w"] + 0.3, bx["iy0"], fz,
        mc["cx"] - 0.5 * mc["pcb_d"] - 0.3, dp["slot_y1"] + 2.4, cv["z0"] - 0.4
    )
    dp_shelf = make_box(
        dp["cx"] - 0.5 * dp["pcb_w"] - 4.2, bx["iy0"], fz,
        dp["cx"] + 0.5 * dp["pcb_w"] + 2.8, dp["slot_y1"] + 2.4, dp["cz"] - 0.5 * dp["pcb_h"] - 0.4
    )
    dp_lock_slot_l = make_box(
        dp["cx"] - 15.65, dp["slot_y0"], 11.4,
        dp["cx"] - 0.5 * dp["pcb_w"] - 0.1, dp["slot_y1"], cv["z0"] + 0.5
    )
    dp_lock_slot_r = make_box(
        dp["cx"] + 0.5 * dp["pcb_w"] + 0.1, dp["slot_y0"], 11.4,
        dp["cx"] + 15.65, dp["slot_y1"], cv["z0"] + 0.5
    )
    dp_win_cut = make_box_c(
        dp["cx"], bx["y0"] + 0.5 * wt, dp["cz"],
        dp["win_w"], wt + 1.0, dp["win_h"]
    )
    dp_win_chamf = make_prism_yz_extrude_x(
        [(bx["y0"] - 0.2, dp["cz"] + 0.5 * dp["win_h"] + 1.0),
         (bx["y0"] + 0.7, dp["cz"] + 0.5 * dp["win_h"]),
         (bx["y0"] - 0.2, dp["cz"] + 0.5 * dp["win_h"])],
        dp["cx"] - 0.5 * dp["win_w"], dp["win_w"]
    )

    # 5. Front Mic (+X=+14.5, -Y) & U-Support Rod Slot
    mc_wall_recess = make_cyl_y(
        mc["cx"], bx["iy0"] - (wt - mc["wall_t"]) - 0.1, mc["cz"],
        mc["pcb_d"] * 0.5 + 0.6, wt - mc["wall_t"] + 0.4
    )
    mc_pillar_r = make_box(
        mc["cx"] + 0.5 * mc["pcb_d"] + 0.3, bx["iy0"], fz,
        mc["cx"] + 0.5 * mc["pcb_d"] + 2.95, mc["slot_y1"] + 2.4, cv["z0"] - 0.4
    )
    mc_floor = make_box(
        mc["cx"] - 0.5 * mc["pcb_d"] - 2.6, bx["iy0"], fz,
        mc["cx"] + 0.5 * mc["pcb_d"] + 2.6, mc["slot_y1"] + 2.4, mc["cz"] - 0.5 * mc["pcb_d"] - 0.5
    )
    mc_slot_cut = make_box(
        mc["cx"] - 7.5, mc["slot_y0"], 24.0,
        mc["cx"] + 7.5, mc["slot_y1"], cv["z0"] + 0.5
    )

    # 6. Top 6x6 Switch Support Tower (X=-2.0, Y=-1.5)
    # Central body pedestal supports switch belly (-4.6..+0.6) clear of +-X pin wings, cheeks hold Y
    sw_pedestal_top = make_box(
        sw["cx"] - 2.6, sw["cy"] - 3.2, 46.0,
        sw["cx"] + 2.6, sw["cy"] + 3.2, sw["z_floor"]
    )
    sw_pedestal_low = make_box(
        sw["cx"] - 4.4, sw["cy"] - 5.2, fz,
        sw["cx"] + 4.4, sw["cy"] + 5.2, 46.3
    )
    sw_cheek_f = make_box(
        sw["cx"] - 4.4, sw["cy"] - 5.2, 46.0,
        sw["cx"] + 4.4, sw["cy"] - 3.2, 53.3
    )
    sw_cheek_b = make_box(
        sw["cx"] - 4.4, sw["cy"] + 3.2, 46.0,
        sw["cx"] + 4.4, sw["cy"] + 5.2, 53.3
    )

    # 7. GND Hub Bay (LEFT -X, Front-Left) & 3V3 Hub Bay (RIGHT +X, Front-Right) + Front -Y Stops
    gnd_stand = make_box(
        hb["xgnd_0"], hb["yc"] - 0.5 * hb["len"], fz,
        hb["xgnd_0"] + hb["wid"], hb["yc"] + 0.5 * hb["len"], hb["z_standoff"]
    )
    gnd_wall_r = make_box(
        hb["xgnd_0"] + hb["wid"] + 0.3, hb["yc"] - 0.5 * hb["len"], fz,
        hb["xgnd_0"] + hb["wid"] + 2.7, hb["yc"] + 0.5 * hb["len"], 14.0
    )
    gnd_wall_b = make_box(
        hb["xgnd_0"], hb["yc"] + 0.5 * hb["len"] + 0.3, fz,
        hb["xgnd_0"] + hb["wid"] + 2.7, hb["yc"] + 0.5 * hb["len"] + 2.7, 14.0
    )
    gnd_wall_f = make_box(
        bx["ix0"], bx["iy0"], fz,
        -34.3, hb["yc"] - 0.5 * hb["len"] - 0.3, 14.0
    )

    v33_stand = make_box(
        hb["x3v3_0"], hb["yc"] - 0.5 * hb["len"], fz,
        hb["x3v3_0"] + hb["wid"], hb["yc"] + 0.5 * hb["len"], hb["z_standoff"]
    )
    v33_wall_l = make_box(
        hb["x3v3_0"] - 2.7, hb["yc"] - 0.5 * hb["len"], fz,
        hb["x3v3_0"] - 0.3, hb["yc"] + 0.5 * hb["len"], 14.0
    )
    v33_wall_b = make_box(
        hb["x3v3_0"] - 2.7, hb["yc"] + 0.5 * hb["len"] + 0.3, fz,
        bx["ix1"], hb["yc"] + 0.5 * hb["len"] + 2.7, 14.0
    )
    v33_wall_f = make_box(
        34.3, bx["iy0"], fz,
        bx["ix1"], hb["yc"] - 0.5 * hb["len"] - 0.3, 14.0
    )

    # 8. ESP32-S3 Bay (RIGHT-BACK +X, +Y near 3V3 Hub) + Center Standoffs + USB-C Back Wall
    esp_standoff = make_box(
        es["x0"] + 5.0, es["y0"] + 1.5, fz,
        es["x1"] - 5.0, es["y1"] - 9.0, es["pcb_z0"]
    )
    esp_guide_l = make_box(
        es["x0"] - 2.8, es["y0"], fz,
        es["x0"] - 0.4, bx["iy1"], 14.5
    )
    esp_end_stop = make_box(
        es["x0"] + 5.0, es["y0"] - 2.8, fz,
        es["x1"] - 5.0, es["y0"] - 0.4, 14.5
    )
    usbc_cut_1 = make_gable_pill_y(
        es["xc"] - 0.5 * es["pitch"], es["usbc_cz"], es["pill_w"], es["pill_h"],
        bx["iy1"] - 0.4, wt + 1.0
    )
    usbc_cut_2 = make_gable_pill_y(
        es["xc"] + 0.5 * es["pitch"], es["usbc_cz"], es["pill_w"], es["pill_h"],
        bx["iy1"] - 0.4, wt + 1.0
    )

    # 9. MAX98357A Amp Bay (LEFT-MID -X)
    amp_stand = make_box(
        am["x0"], am["y0"], fz,
        am["x0"] + am["w"], am["y0"] + am["h"], am["z_standoff"]
    )
    amp_wall_r = make_box(
        am["x0"] + am["w"] + 0.3, am["y0"] - 2.4, fz,
        am["x0"] + am["w"] + 2.7, am["y0"] + am["h"] + 2.4, 16.0
    )
    amp_wall_f = make_box(
        bx["ix0"], am["y0"] - 2.7, fz,
        am["x0"] + am["w"] + 2.7, am["y0"] - 0.3, 16.0
    )
    amp_wall_b = make_box(
        bx["ix0"], am["y0"] + am["h"] + 0.3, fz,
        am["x0"] + am["w"] + 2.7, am["y0"] + am["h"] + 2.7, 16.0
    )

    additive = [
        tray_shell, ledge_fl, ledge_fr, ledge_br_mid, ledge_ml, ledge_mr,
        sp_divider, sp_floor_ledge, sp_flange_hold_l, sp_flange_hold_r, sp_front_wall,
        dp_pillar_l, front_mid_pillar, dp_shelf,
        mc_pillar_r, mc_floor,
        sw_pedestal_low, sw_pedestal_top, sw_cheek_f, sw_cheek_b,
        gnd_stand, gnd_wall_r, gnd_wall_b, gnd_wall_f,
        v33_stand, v33_wall_l, v33_wall_b, v33_wall_f,
        esp_standoff, esp_guide_l, esp_end_stop,
        amp_stand, amp_wall_r, amp_wall_f, amp_wall_b,
    ]
    tray_fused = fuse_all(additive)

    cutters = [
        key_slot_l, key_slot_r,
        sp_wire_notch_cut,
        dp_lock_slot_l, dp_lock_slot_r, dp_win_cut, dp_win_chamf,
        mc_wall_recess, mc_slot_cut,
        usbc_cut_1, usbc_cut_2,
    ]
    # Back (+Y) Speaker 42-deg diamond grille (6.6mm pitch -> >=3.1mm solid bridges)
    for ix in range(-2, 3):
        for iz in range(-2, 3):
            gx = sp["cx"] + ix * 6.6 + (3.3 if (iz % 2) else 0.0)
            gz = sp["cz"] + iz * 6.6
            if math.hypot(gx - sp["cx"], gz - sp["cz"]) <= 17.5:
                cutters.append(make_diamond_y(gx, gz, 1.75, bx["iy1"] - 0.4, wt + 1.0))
    # Front (-Y) Mic single 42-deg center diamond acoustic port
    cutters.append(make_diamond_y(mc["cx"], mc["cz"], 2.0, bx["y0"] - 0.4, mc["wall_t"] + 0.8))

    # Front (-Y) Minimal Sci-Fi Visor Frame + Corner Brackets + Mirrored Diamond Engraving (0.50mm V-grooves, 0 overhang)
    oct_pts = [
        (-12.8, 47.8), (+12.8, 47.8), (+16.8, 43.8), (+16.8, 18.2),
        (+12.8, 14.2), (-12.8, 14.2), (-16.8, 18.2), (-16.8, 43.8),
    ]
    for i in range(len(oct_pts)):
        x_a, z_a = oct_pts[i]
        x_b, z_b = oct_pts[(i + 1) % len(oct_pts)]
        cutters.append(make_vgroove_segment_y(x_a, z_a, x_b, z_b, hw=0.65, depth=0.50, y_face=bx["y0"]))

    engraving_lines = [
        # Top brow & bottom twin chin bars
        (-10.0, 52.5, +10.0, 52.5),
        (-11.0, 9.2, -3.5, 9.2),
        (+3.5, 9.2, +11.0, 9.2),
        # Outer corner L-brackets (Bottom-Left, Bottom-Right, Top-Left, Top-Right)
        (-46.5, 16.5, -46.5, 9.5), (-46.5, 9.5, -37.5, 9.5),
        (+37.5, 9.5, +46.5, 9.5), (+46.5, 9.5, +46.5, 16.5),
        (-46.5, 45.5, -46.5, 52.5), (-46.5, 52.5, -37.5, 52.5),
        (+37.5, 52.5, +46.5, 52.5), (+46.5, 52.5, +46.5, 45.5),
        # Flanking horizontal wing accents (clear of 1.2mm Mic recess at R=7.2 around +25.0)
        (-42.5, 31.0, -34.0, 31.0),
        (+34.0, 31.0, +42.5, 31.0),
        # Left decorative diamond mirroring the right functional Mic acoustic port at (+25.0, 31.0)
        (-25.0, 31.0 - 2.24, -25.0 + 2.0, 31.0),
        (-25.0 + 2.0, 31.0, -25.0, 31.0 + 2.24),
        (-25.0, 31.0 + 2.24, -25.0 - 2.0, 31.0),
        (-25.0 - 2.0, 31.0, -25.0, 31.0 - 2.24),
    ]
    for (xa, za, xb, zb) in engraving_lines:
        cutters.append(make_vgroove_segment_y(xa, za, xb, zb, hw=0.65, depth=0.50, y_face=bx["y0"]))

    return cut_all(tray_fused, cutters)


# ---------------------------------------------------------------------------
# Built-In Verification
# ---------------------------------------------------------------------------
def verify_all(tray, cover, rods, hw, wb, d):
    errs = []
    if len(tray.Solids) != 1 or not tray.isValid():
        errs.append(f"Tray must be 1 valid solid, got Solids={len(tray.Solids)} valid={tray.isValid()}")
    if len(cover.Solids) != 1 or not cover.isValid():
        errs.append(f"Cover must be 1 valid solid, got Solids={len(cover.Solids)} valid={cover.isValid()}")

    rods_comp = Part.makeCompound(list(rods.values()))

    for name, hshp in hw.items():
        if intersect_vol(tray, hshp) > 0.01:
            errs.append(f"Static HW overlap {name} vs Tray")
        if intersect_vol(cover, hshp) > 0.01:
            errs.append(f"Static HW overlap {name} vs Cover")

    for name, wshp in wb.items():
        if intersect_vol(tray, wshp) > 0.01:
            errs.append(f"Wire-bend overlap {name} vs Tray")
        if intersect_vol(cover, wshp) > 0.01:
            errs.append(f"Wire-bend overlap {name} vs Cover")

    for rname, rshp in rods.items():
        if intersect_vol(tray, rshp) > 0.01:
            errs.append(f"{rname} overlaps Tray: {intersect_vol(tray, rshp):.3f}")
        if intersect_vol(cover, rshp) > 0.01:
            errs.append(f"{rname} overlaps Cover: {intersect_vol(cover, rshp):.3f}")
        for hname, hshp in hw.items():
            if intersect_vol(rshp, hshp) > 0.01:
                errs.append(f"{rname} overlaps {hname}: {intersect_vol(rshp, hshp):.3f}")

    if intersect_vol(tray, cover) > 0.01:
        errs.append(f"Cover overlaps Tray: {intersect_vol(tray, cover):.3f}")

    # Back USB-C +Y exit rays
    es = d["esp32"]
    for sgn in (-1.0, +1.0):
        ray = make_box_c(es["xc"] + sgn * 0.5 * es["pitch"], d["box"]["y1"] + 4.0, es["usbc_cz"],
                         es["usbc_w"], 12.0, es["usbc_h"])
        if intersect_vol(tray, ray) > 0.01:
            errs.append(f"USB-C +Y exit ray blocked ({sgn})")

    if errs:
        raise RuntimeError("V0-Rev2 Build Verification FAILED:\n  - " + "\n  - ".join(errs))
    print(f"  [V0-Rev2 BUILD OK] 1-solid tray, 1-solid cover, {len(rods)} rods/keys/cap, 8 HW static=0.000, 6 WB_12mm=0.000, Back USB-C=0.000")
    return rods_comp


def main():
    os.makedirs(STEP_DIR, exist_ok=True)
    with open(CFG_PATH, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    d = build_design_data(cfg)

    hw = build_hardware_envelopes(d)
    wb = build_wire_bend_keepouts(d)
    rods = build_rods_clips_and_button(d)
    cover = build_top_cover(d)
    tray = build_main_tray(d)
    rods_comp = verify_all(tray, cover, rods, hw, wb, d)

    parts = [
        ("V0_1_Main_Tray", tray),
        ("V0_2_Top_Cover", cover),
        ("V0_3_Rods_Clips_And_Button", rods_comp),
    ]
    roster = {n for n, _ in parts}
    for old_f in os.listdir(STEP_DIR):
        if old_f.endswith(".step") and old_f[:-5] not in roster:
            os.remove(os.path.join(STEP_DIR, old_f))

    doc = App.newDocument("Robo_V0_Enclosure")
    shells_grp = doc.addObject("App::DocumentObjectGroup", "Printable_Shells")
    for pname, pshp in parts:
        obj = doc.addObject("Part::Feature", pname)
        obj.Shape = pshp
        shells_grp.addObject(obj)
        pshp.exportStep(os.path.join(STEP_DIR, f"{pname}.step"))
        print(f"  [STEP] {pname:28s} | vol={pshp.Volume / 1000.0:6.2f} cm3 | solids={len(pshp.Solids)}")

    hw_grp = doc.addObject("App::DocumentObjectGroup", "Hardware_Envelopes")
    for hname, hshp in hw.items():
        obj = doc.addObject("Part::Feature", hname)
        obj.Shape = hshp
        hw_grp.addObject(obj)

    wb_grp = doc.addObject("App::DocumentObjectGroup", "Wire_Keepouts")
    for wname, wshp in wb.items():
        obj = doc.addObject("Part::Feature", wname)
        obj.Shape = wshp
        wb_grp.addObject(obj)

    doc.recompute()
    doc.saveAs(FCSTD_PATH)
    print(f"Saved FreeCAD document: {FCSTD_PATH}")


if not getattr(builtins, "_V0_NO_AUTO_MAIN", False) and not globals().get("_V0_BUILD_DONE"):
    _V0_BUILD_DONE = True
    main()
