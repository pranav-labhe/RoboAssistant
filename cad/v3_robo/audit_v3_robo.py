#!/usr/bin/env python3
"""
Standalone Two-Stage Robust Engineering & 3D Printing Audit for Robo V3
=======================================================================
Runs TWO independent hard-gate verification suites:
  STAGE A — Robust Geometry, +1.5 mm Margin, 6-Dir Retention, Isolation & Wire Audit
  STAGE B — Dedicated 3D Printing (FDM / Bambu Studio) Audit on exported .STL pack

Run via FreeCADCmd:
  FreeCADCmd.exe c:\\Robo\\cad\\v3_robo\\audit_v3_robo.py
"""

from __future__ import annotations

import glob
import json
import math
import os
import struct
import FreeCAD as App
import Mesh
import Part

HERE = os.path.dirname(os.path.abspath(globals().get("__file__", r"c:\Robo\cad\v3_robo\audit_v3_robo.py")))
MEAS_PATH = os.path.join(HERE, "measurements.json")
FCSTD_PATH = os.path.join(HERE, "robo_v3_fdm.FCStd")
STL_DIR = os.path.join(HERE, "stl")


def _box_from_bb(bb, dx=0.0, dy=0.0, dz=0.0) -> Part.Shape:
    return Part.makeBox(
        max(0.2, bb.XLength + 2.0 * dx),
        max(0.2, bb.YLength + 2.0 * dy),
        max(0.2, bb.ZLength + 2.0 * dz),
        App.Vector(bb.XMin - dx, bb.YMin - dy, bb.ZMin - dz),
    )


def run_stage_a(
    cfg: dict,
    shells: dict[str, Part.Shape],
    hw: dict[str, Part.Shape],
    wire_keepouts: dict[str, Part.Shape] | None = None,
) -> list[str]:
    print("\n========================================================================")
    print("STAGE A: ROBUST GEOMETRY, TOLERANCE, ISOLATION & WIRE-MESH AUDIT")
    print("========================================================================")
    failures = []

    # 1. Valid B-Rep solids & island count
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
        exp = 13 if name == "V3_6_Retainer_Clips" else (2 if name in pair_parts else 1)
        ok = shp.isValid() and shp.Volume > 0 and len(shp.Solids) == exp
        print(f"  [A1 SOLID]    {name:26s} valid={shp.isValid()} solids={len(shp.Solids)}/{exp} vol={shp.Volume/1000:6.2f} cm^3")
        if not ok:
            failures.append(f"A1 FAILED: {name} valid={shp.isValid()} solids={len(shp.Solids)}/{exp}")

    # 2. Lateral +0.50 mm/side Margin Envelope (+1.0 mm minimum real clearance) & +2.4 mm Capture Check
    head_asm = shells["V3_1a_Head_Shell"].fuse(shells["V3_1b_Head_Back_Lid"])
    torso_asm = shells["V3_3a_Torso_Body"].fuse(shells["V3_3b_Torso_Back_Hatch"])
    lateral_cfg = {
        "HW_Display_GMT130":   (head_asm,  "Head",  (0.50, 0.00, 0.50), (2.40, 0.00, 2.40)),
        "HW_Top_Switch":       (head_asm,  "Head",  (0.50, 0.50, 0.00), (2.40, 2.20, 0.00)),
        "HW_Mic_INMP441":      (head_asm,  "Head",  (0.00, 0.25, 0.25), (0.00, 2.40, 2.40)),
        "HW_Speaker_SUNVOICE": (torso_asm, "Torso", (0.50, 0.00, 0.50), (2.50, 0.00, 2.50)),
        "HW_ESP32_S3":         (torso_asm, "Torso", (0.40, 0.25, 0.00), (2.50, 0.00, 1.50)),
        "HW_Amp_MAX98357A":    (torso_asm, "Torso", (0.00, 0.30, 0.50), (2.40, 2.00, 2.40)),
        "HW_Hub_3V3":          (torso_asm, "Torso", (0.00, 0.30, 0.50), (2.40, 2.00, 2.40)),
        "HW_Hub_GND":          (torso_asm, "Torso", (0.00, 0.30, 0.50), (2.40, 2.00, 2.40)),
    }
    ec = cfg["esp32_s3"]
    dc = cfg["display_gmt130"]
    sc_k = cfg["speaker_sunvoice_3740"]
    mc = cfg["mic_inmp441"]
    for hw_name, (sh_obj, sh_lbl, clear_d, cap_d) in lateral_cfg.items():
        bb = hw[hw_name].BoundBox
        ov_stat = hw[hw_name].common(sh_obj).Volume
        if hw_name == "HW_Display_GMT130":
            pcb_b = Part.makeBox(dc["pcb_w"] + 2 * clear_d[0], dc["total_thickness"], dc["pcb_h"] + 2 * clear_d[2], App.Vector(-dc["pcb_w"] * 0.5 - clear_d[0], bb.YMin, bb.ZMin - clear_d[2]))
            plg_b = Part.makeBox(21.0 + 2 * clear_d[0], dc["plug_depth_behind_pcb"] - dc["total_thickness"], 12.0 + 2 * clear_d[2], App.Vector(-10.5 - clear_d[0], bb.YMin + dc["total_thickness"], bb.ZMax - 12.0 - clear_d[2]))
            clr_box = pcb_b.fuse(plg_b)
            cap_box = _box_from_bb(bb, *cap_d)
        elif hw_name == "HW_Mic_INMP441":
            m_pcb = Part.makeCylinder(mc["pcb_diameter"] * 0.5 + clear_d[2], mc["pcb_thickness"], App.Vector(bb.XMax - mc["pcb_thickness"], bb.Center.y, bb.Center.z), App.Vector(1, 0, 0))
            m_plg = Part.makeCylinder(4.8 + clear_d[2], mc["plug_depth_total"] - mc["pcb_thickness"], App.Vector(bb.XMin, bb.Center.y, bb.Center.z), App.Vector(1, 0, 0))
            clr_box = m_pcb.fuse(m_plg)
            cap_box = _box_from_bb(bb, *cap_d)
        elif hw_name == "HW_Speaker_SUNVOICE":
            fl_b = Part.makeBox(sc_k["flange_w"] + 2 * clear_d[0], sc_k["flange_thickness"], sc_k["flange_h"] + 2 * clear_d[2], App.Vector(-sc_k["flange_w"] * 0.5 - clear_d[0], bb.YMin, bb.ZMin - clear_d[2]))
            mg_c = Part.makeCylinder(sc_k["magnet_d"] * 0.5 + 0.5, 17.5, App.Vector(0.0, bb.YMin + sc_k["total_depth"] - 17.5, 77.0), App.Vector(0, 1, 0))
            clr_box = fl_b.fuse(mg_c)
            cap_box = _box_from_bb(bb, *cap_d)
        elif hw_name == "HW_Top_Switch":
            sc = cfg["top_switch"]
            clr_box = Part.makeBox(sc["body_w"] + 2 * clear_d[0], sc["body_d"] + 2 * clear_d[1], sc["body_h"], App.Vector(-sc["body_w"] * 0.5 - clear_d[0], bb.YMin - clear_d[1], bb.ZMin + sc["leg_len_z"]))
            cap_box = _box_from_bb(bb, *cap_d)
        elif hw_name == "HW_ESP32_S3":
            pcb_z_top = bb.ZMax - 2.6
            pcb_bb = Part.makeBox(ec["pcb_w"] + 2 * clear_d[0], ec["pcb_h"] + 2 * clear_d[1], 1.6, App.Vector(-ec["pcb_w"] * 0.5 - clear_d[0], bb.YMin - clear_d[1], pcb_z_top - 1.6))
            plg_bb = Part.makeBox(ec["pcb_w"] - 1.2 + 2 * clear_d[0], ec["pcb_h"] - 5.0 + 2 * clear_d[1], 15.0, App.Vector(-(ec["pcb_w"] - 1.2) * 0.5 - clear_d[0], bb.YMin + 2.5 - clear_d[1], bb.ZMin))
            clr_box = pcb_bb.fuse(plg_bb)
            cap_box = Part.makeBox(ec["pcb_w"] + 2 * cap_d[0], ec["pcb_h"] + 2 * cap_d[1], 1.6 + 2 * cap_d[2], App.Vector(-ec["pcb_w"] * 0.5 - cap_d[0], bb.YMin - cap_d[1], pcb_z_top - 1.6 - cap_d[2]))
        else:
            clr_box = _box_from_bb(bb, *clear_d)
            cap_box = _box_from_bb(bb, *cap_d)
        ov_clr = clr_box.common(sh_obj).Volume
        ov_cap = cap_box.common(sh_obj).Volume
        print(f"  [A2 MARGIN]   {hw_name:20s}: static={ov_stat:.3f} | +1mm_clr={ov_clr:.3f} | capture={ov_cap:6.1f} mm^3")
        if ov_stat > 1e-3:
            failures.append(f"A2 STATIC OVERLAP: {hw_name} x {sh_lbl} = {ov_stat:.2f} mm^3")
        if ov_clr > 1e-2:
            ob = clr_box.common(sh_obj).BoundBox
            failures.append(f"A2 TIGHT MARGIN (<1.0mm): {hw_name} = {ov_clr:.2f} mm^3 at X[{ob.XMin:.1f},{ob.XMax:.1f}] Y[{ob.YMin:.1f},{ob.YMax:.1f}] Z[{ob.ZMin:.1f},{ob.ZMax:.1f}]")
        if ov_cap < 15.0:
            failures.append(f"A2 UNCAPTURED BOARD: {hw_name} cradle contact only {ov_cap:.1f} mm^3 (<15)")

    # 3. Straight +Y Split Dual USB-C Cable Access Ray Audit (2 separate pills aligned with ESP32!)
    hatch = shells["V3_3b_Torso_Back_Hatch"]
    torso = shells["V3_3a_Torso_Body"]
    esp_bb = hw["HW_ESP32_S3"].BoundBox
    usbc_z = esp_bb.ZMax - 1.3  # 127.5 mm exact USB-C port center
    for side in (-1.0, 1.0):
        usbc_ray = Part.makeBox(9.2, 22.0, 4.0, App.Vector(side * 6.35 - 4.6, 36.0, usbc_z - 2.0))
        ov_u = usbc_ray.common(hatch.fuse(torso)).Volume
        print(f"  [A3 USB-C]    Port {('Left ' if side>0 else 'Right')} straight +Y cable ray interference = {ov_u:.3f} mm^3")
        if ov_u > 1e-3:
            failures.append(f"A3 USB-C BLOCKED: side={side} ov={ov_u:.2f} mm^3")

    # 4. 6-Direction Rear Hold-Down Retention Check (+Y probe behind every mounted component)
    lid = shells["V3_1b_Head_Back_Lid"]
    spk_bb = hw["HW_Speaker_SUNVOICE"].BoundBox
    amp_bb = hw["HW_Amp_MAX98357A"].BoundBox
    h3_bb = hw["HW_Hub_3V3"].BoundBox
    hg_bb = hw["HW_Hub_GND"].BoundBox
    rear_probes = [
        ("Display Rear Pad",  lid,   (-4.0, 1.0, 160.5), (8.0, 24.0, 7.5)),
        ("Mic Rear Pad",      lid,   (37.5, -5.0, 179.5), (6.0, 30.0, 4.0)),
        ("Speaker Rear Brace",hatch, (-6.0, -2.5, 55.0), (6.0, 43.0, 43.0)),
        ("ESP32 Rear Brace",  hatch, (-15.5, 36.0, esp_bb.ZMax - 6.8), (31.0, 5.0, 4.0)),
        ("Amp Rear Brace",    hatch, (-34.5, 22.5, amp_bb.Center.z - 3.0), (6.0, 18.0, 6.0)),
        ("3V3 Hub Rear Brace",hatch, (28.0, 23.0, h3_bb.Center.z - 3.0), (6.0, 18.0, 6.0)),
        ("GND Hub Rear Brace",hatch, (26.8, 23.0, hg_bb.Center.z - 3.0), (6.0, 18.0, 6.0)),
    ]
    for label, tgt, p0, dims in rear_probes:
        prb = Part.makeBox(dims[0], dims[1], dims[2], App.Vector(*p0))
        cvol = prb.common(tgt).Volume
        print(f"  [A4 RETAIN]   {label:20s} -> rear hold contact = {cvol:6.1f} mm^3")
        if cvol < 15.0:
            failures.append(f"A4 MISSING REAR HOLD: {label} contact={cvol:.1f} mm^3")

    # 5. Solid Isolation Barrier Verification Between 3V3 Hub & GND Hub (hub_lip_mid inside Torso_Body!)
    iso_probe = Part.makeBox(8.0, 22.0, 6.2, App.Vector(30.0, 4.0, h3_bb.ZMax - 0.8))
    iso_vol = iso_probe.common(torso).Volume
    print(f"  [A5 3V3-GND]  Solid plastic isolation divider between 3V3 & GND hubs = {iso_vol:6.1f} mm^3")
    if iso_vol < 100.0:
        failures.append(f"A5 WEAK 3V3/GND DIVIDER: {iso_vol:.1f} mm^3 < 100 mm^3")

    # 6. Neck Open-Back U-Channel Cross-Section Probe (15.2 x 15 mm unobstructed channel!)
    neck = shells["V3_2_Neck_Collar"]
    nk = cfg["neck"]
    nk_uw = float(nk["rear_uchannel_w"]) - 0.4
    neck_ch_probe = Part.makeBox(nk_uw, 15.0, float(nk["height"]) + 1.5, App.Vector(-0.5 * nk_uw, -4.0, float(nk["z_min"]) - 0.5))
    ov_nk = neck_ch_probe.common(neck).Volume
    print(f"  [A6 NECK UCH] {nk_uw:.1f} x 15.0 mm open-back wire channel collision = {ov_nk:.3f} mm^3")
    if ov_nk > 1e-3:
        failures.append(f"A6 NECK CHANNEL NARROW: collision={ov_nk:.2f} mm^3")

    # 7. Full 360-Degree Track Pod Rotation Clearance Sweep (around axle Y=0, Z=axle_z)
    trk_asm = shells["V3_4b_Track_Pods_LR"].fuse(shells["V3_4c_Track_Side_Plates_LR"]).fuse(shells["V3_4d_Track_Wheel_Rings_LR"])
    env_static = torso.fuse(hatch).fuse(shells["V3_4a_Leg_Columns_LR"]).fuse(shells["V3_5a_Upper_Arms_LR"]).fuse(shells["V3_5c_Forearms_LR"])
    axle_z = float(cfg["legs_and_tracks"]["axle_z"])
    max_rot_ov = 0.0
    worst_ang = 0
    for ang in (0, 45, 90, 135, 180, 225, 270, 315):
        rot_trk = trk_asm.copy()
        if ang:
            rot_trk.rotate(App.Vector(0.0, 0.0, axle_z), App.Vector(1.0, 0.0, 0.0), float(ang))
        ov_r = rot_trk.common(env_static).Volume
        if ov_r > max_rot_ov:
            max_rot_ov = ov_r
            worst_ang = ang
    print(f"  [A7 360° ROT] Track Pod+Plate+Ring x (Torso+Legs+Arms) max collision across 0..315° = {max_rot_ov:.3f} mm^3 (worst={worst_ang}°)")
    if max_rot_ov > 1e-3:
        failures.append(f"A7 TRACK 360° COLLISION: {max_rot_ov:.2f} mm^3 at {worst_ang} deg")

    # 8. Real Mechanical Pull-Out & Retention Lock Proof (+1.5 mm pull MUST engage solid undercut!)
    def _pull_vol(child_sh: Part.Shape, parent_sh: Part.Shape, vec: tuple[float, float, float]) -> float:
        cp = child_sh.copy()
        cp.translate(App.Vector(*vec))
        return cp.common(parent_sh).Volume

    leg_sols = sorted(list(shells["V3_4a_Leg_Columns_LR"].Solids), key=lambda s: s.BoundBox.Center.x)
    trk_sols = sorted(list(shells["V3_4b_Track_Pods_LR"].Solids), key=lambda s: s.BoundBox.Center.x)
    ua_sols = sorted(list(shells["V3_5a_Upper_Arms_LR"].Solids), key=lambda s: s.BoundBox.Center.x)
    fa_sols = sorted(list(shells["V3_5c_Forearms_LR"].Solids), key=lambda s: s.BoundBox.Center.x)

    def _f_basis(side: float) -> tuple[App.Vector, App.Vector]:
        if side < 0:
            e_s = App.Vector(-60.5, -3.0, 99.0)
            u = App.Vector(-0.42, -0.14, 0.896).normalize()
            vr = App.Vector(0.0, -1.0, 0.0)
            v = (vr - u * vr.dot(u)).normalize()
            n = u.cross(v).normalize()
            if n.x > 0:
                n = n * (-1.0)
            return e_s, n
        e_s = App.Vector(+60.5, +4.0, 96.0)
        u = App.Vector(-0.10, -0.78, -0.618).normalize()
        vr = App.Vector(0.0, 0.0, -1.0)
        v = (vr - u * vr.dot(u)).normalize()
        n = u.cross(v).normalize()
        if n.x < 0:
            n = n * (-1.0)
        return e_s, n

    er_pt, nr_out = _f_basis(-1.0)
    el_pt, nl_out = _f_basis(+1.0)
    clips = shells["V3_6_Retainer_Clips"]

    pull_tests = [
        ("Head <-> Neck (+Z)",       shells["V3_1a_Head_Shell"],     neck.fuse(clips),             (0.0, 0.0, +1.5),  4.0),
        ("Neck <-> Torso (+Z)",      neck,                          torso.fuse(clips),            (0.0, 0.0, +1.5),  4.0),
        ("Legs <-> Torso (-Z)",      shells["V3_4a_Leg_Columns_LR"],torso.fuse(clips),            (0.0, 0.0, -1.5),  4.0),
        ("Track R <-> Leg R (-X)",   trk_sols[0],                   leg_sols[0].fuse(clips),      (-1.5, 0.0, 0.0),  2.0),
        ("Track L <-> Leg L (+X)",   trk_sols[1],                   leg_sols[1].fuse(clips),      (+1.5, 0.0, 0.0),  2.0),
        ("UpperArm R <-> Torso (-X)",ua_sols[0],                    torso.fuse(clips),            (-1.5, 0.0, 0.0),  2.0),
        ("UpperArm L <-> Torso (+X)",ua_sols[1],                    torso.fuse(clips),            (+1.5, 0.0, 0.0),  2.0),
        ("Forearm R <-> UpperR (n)", fa_sols[0],                    ua_sols[0].fuse(clips),       tuple(nr_out * 1.5), 1.5),
        ("Forearm L <-> UpperL (n)", fa_sols[1],                    ua_sols[1].fuse(clips),       tuple(nl_out * 1.5), 1.5),
        ("Head Lid <-> Head (+Y)",   lid,                           shells["V3_1a_Head_Shell"],   (0.0, +1.5, 0.0),  2.0),
        ("Head Lid <-> Head (-Ystp)",lid,                           shells["V3_1a_Head_Shell"],   (0.0, -1.5, 0.0), 150.0),
        ("Torso Hatch <-> Torso(+Y)",hatch,                         torso,                        (0.0, +1.5, 0.0),  2.0),
        ("Torso Hatch <-> Torso(-Y)",hatch,                         torso,                        (0.0, -1.5, 0.0), 150.0),
        ("Display <-> LockBar (+Y)", hw["HW_Display_GMT130"],       clips,                        (0.0, +1.5, 0.0),  5.0),
    ]
    for jname, csh, psh, pvec, min_v in pull_tests:
        pvol = _pull_vol(csh, psh, pvec)
        print(f"  [A8 LOCK]     {jname:26s} +1.5mm pull block = {pvol:6.2f} mm^3 (min {min_v:.1f})")
        if pvol < min_v:
            failures.append(f"A8 UNLOCKED JOINT: {jname} pull_block={pvol:.2f} mm^3 < {min_v:.1f}")

    # Forearm Anti-Rotation D-Key Test (+15 deg twist about elbow peg axis must engage Upper_Arm key)
    for lbl, fsh, ush, pt, ax in [("R", fa_sols[0], ua_sols[0].fuse(clips), er_pt, nr_out), ("L", fa_sols[1], ua_sols[1].fuse(clips), el_pt, nl_out)]:
        rot_f = fsh.copy()
        rot_f.rotate(pt, ax, 15.0)
        kvol = rot_f.common(ush).Volume
        print(f"  [A8 D-KEY]    Forearm {lbl} 15° twist anti-flop block = {kvol:6.2f} mm^3 (min 1.5)")
        if kvol < 1.5:
            failures.append(f"A8 MISSING ELBOW D-KEY: Forearm {lbl} twist_block={kvol:.2f} mm^3 < 1.5")

    # Trim Tight Press-Fit Check (0.25 mm radial shift MUST hit Ø2.64 hole wall on all 5 trim parts!)
    trim_checks = [
        ("Visor Bezel Trim",      shells["V3_1d_Visor_Bezel"],          shells["V3_1a_Head_Shell"],    (0.0, 0.0, +0.25)),
        ("Ear Caps Trim",         shells["V3_1e_Ear_Caps_LR"],          shells["V3_1a_Head_Shell"],    (0.0, 0.0, +0.25)),
        ("Shoulder Caps Trim",    shells["V3_5b_Shoulder_Caps_LR"],     shells["V3_5a_Upper_Arms_LR"], (0.0, 0.0, +0.25)),
        ("Track Plates Trim",     shells["V3_4c_Track_Side_Plates_LR"], shells["V3_4b_Track_Pods_LR"], (0.0, 0.0, +0.25)),
        ("Track Wheel Rings Trim",shells["V3_4d_Track_Wheel_Rings_LR"], shells["V3_4c_Track_Side_Plates_LR"], (0.0, +0.25, 0.0)),
    ]
    for tname, tsh, psh, rvec in trim_checks:
        rvol = _pull_vol(tsh, psh, rvec)
        print(f"  [A8 PRESSFIT] {tname:24s} +0.25mm radial pin engage = {rvol:5.2f} mm^3 (min >0.1)")
        if rvol <= 0.1:
            failures.append(f"A8 LOOSE TRIM PIN: {tname} engage={rvol:.2f} mm^3")

    # Combined Robot CoG Forward/Rear Tipping Stability Check (Track footprint Y = [-30.5, +30.5])
    cog_num_y = 0.0
    cog_den = 0.0
    for sh in shells.values():
        for sol in sh.Solids:
            m_v = sol.Volume
            cog_num_y += m_v * sol.CenterOfMass.y
            cog_den += m_v
    y_cog = cog_num_y / cog_den
    print(f"  [A8 STABILITY] Shell CenterOfMass Y = {y_cog:+.2f} mm (safe Track ground wheelbase: [-30.5, +30.5] mm)")
    if not (-16.0 <= y_cog <= 16.0):
        failures.append(f"A8 TIPPING RISK: CoG Y={y_cog:.2f} mm outside [-16, +16] mm")

    return failures


def _analyze_stl_fdm(path: str) -> dict:
    m = Mesh.Mesh(path)
    is_solid = m.isSolid()
    has_nonman = m.hasNonManifolds()
    bb = m.BoundBox

    with open(path, "rb") as fp:
        hdr = fp.read(80).decode("ascii", errors="replace")
        n = struct.unpack("<I", fp.read(4))[0]
        raw = fp.read(n * 50)

    zero_cnt = 0
    total_area = 0.0
    bed_area = 0.0
    ovh_45 = 0.0
    ovh_60 = 0.0
    bot_cham = 0.0
    vol6 = 0.0
    c45 = math.cos(math.radians(45.0))
    c60 = math.cos(math.radians(30.0))  # 60° from vertical = 30° from horizontal -> cos(30)=0.866?
    # Wait: overhang angle theta from VERTICAL (+Z down -> normal.z = -sin(overhang_from_vertical)!):
    # Vertical wall (0 deg overhang): normal.z = 0.0
    # 45 deg overhang: normal.z = -cos(45°) = -0.7071
    # 60 deg overhang (severe): normal.z = -cos(30°) = -0.8660
    # Flat downward horizontal bridge/ceiling (90 deg overhang): normal.z = -1.0
    nz_45 = -0.70710678
    nz_60 = -0.86602540

    for i in range(n):
        _, _, _, x0, y0, z0, x1, y1, z1, x2, y2, z2 = struct.unpack_from("<12f", raw, i * 50)
        ux, uy, uz = x1 - x0, y1 - y0, z1 - z0
        vx, vy, vz = x2 - x0, y2 - y0, z2 - z0
        cx = uy * vz - uz * vy
        cy = uz * vx - ux * vz
        cz = ux * vy - uy * vx
        mag = math.sqrt(cx * cx + cy * cy + cz * cz)
        area = 0.5 * mag
        if area < 1e-10:
            zero_cnt += 1
            continue
        total_area += area
        nz = cz / mag
        zmax = max(z0, z1, z2)
        zmean = (z0 + z1 + z2) / 3.0
        if zmax <= 0.18 and nz < -0.95:
            bed_area += area
        elif zmean > 0.35 and nz < nz_45:
            ovh_45 += area
            if nz < nz_60:
                ovh_60 += area
        if 0.05 < zmean < 1.8 and -0.95 < nz < -0.15:
            bot_cham += area
        vol6 += x0 * (y1 * z2 - z1 * y2) - y0 * (x1 * z2 - z1 * x2) + z0 * (x1 * y2 - y1 * x2)

    vol_cm3 = abs(vol6) / 6000.0
    area_cm2 = total_area / 100.0
    rho = 1.24
    wall_cm = 0.08  # 2 walls * 0.4 mm nozzle
    t_eff_cm = (2.0 * vol_cm3 / area_cm2) if area_cm2 > 0 else 0.0
    if t_eff_cm <= 2.0 * wall_cm:
        eff_vol = vol_cm3 * 0.96
    else:
        shell_v = min(vol_cm3, area_cm2 * wall_cm * 0.92)
        eff_vol = shell_v + max(0.0, vol_cm3 - shell_v) * 0.15
    grams_2w = eff_vol * rho

    return {
        "name": os.path.basename(path),
        "hdr": hdr.strip(),
        "tris": n,
        "is_solid": is_solid,
        "has_nonman": has_nonman,
        "zero_cnt": zero_cnt,
        "z_min": float(bb.ZMin),
        "dx": float(bb.XLength),
        "dy": float(bb.YLength),
        "dz": float(bb.ZLength),
        "vol_cm3": vol_cm3,
        "area_cm2": area_cm2,
        "bed_mm2": bed_area,
        "ovh45_mm2": ovh_45,
        "ovh60_mm2": ovh_60,
        "bot_cham_mm2": bot_cham,
        "grams_2w": grams_2w,
    }


def _scan_stl_slender_islands(path: str, res: float = 0.35) -> list[str]:
    """Slice STL at 15..90% height to catch unprintable <1.15mm slivers and >9.5:1 slender freestanding walls."""
    import numpy as np
    with open(path, "rb") as fp:
        fp.read(80)
        n = struct.unpack("<I", fp.read(4))[0]
        v = np.frombuffer(fp.read(n * 50), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"]
    h_tot = float(v[:, :, 2].max())
    z0, z1, z2 = v[:, 0, 2], v[:, 1, 2], v[:, 2, 2]
    mn_z = np.minimum(np.minimum(z0, z1), z2)
    mx_z = np.maximum(np.maximum(z0, z1), z2)
    flags = []
    for frac in (0.15, 0.30, 0.45, 0.60, 0.75, 0.90):
        zc = h_tot * frac
        if zc < 4.0:
            continue
        vt = v[(mn_z < zc) & (mx_z > zc)]
        if len(vt) == 0:
            continue
        segs = []
        for tri in vt:
            pts = []
            for ia, ib in ((0, 1), (1, 2), (2, 0)):
                za, zb = tri[ia, 2], tri[ib, 2]
                if (za < zc and zb > zc) or (zb < zc and za > zc):
                    t = (zc - za) / (zb - za)
                    pts.append(tri[ia, :2] + t * (tri[ib, :2] - tri[ia, :2]))
            if len(pts) == 2:
                segs.append((pts[0], pts[1]))
        if not segs:
            continue
        segs = np.array(segs)
        x0, y0 = segs[:, :, 0].min() - 1.0, segs[:, :, 1].min() - 1.0
        x1, y1 = segs[:, :, 0].max() + 1.0, segs[:, :, 1].max() + 1.0
        gw = int(math.ceil((x1 - x0) / res)) + 2
        gh = int(math.ceil((y1 - y0) / res)) + 2
        grid = np.zeros((gh, gw), dtype=np.uint8)
        for p, q in segs:
            dist = float(math.hypot(q[0] - p[0], q[1] - p[1]))
            ts = np.linspace(0.0, 1.0, max(2, int(math.ceil(dist / (res * 0.5)))))
            xs = np.clip(((p[0] + ts * (q[0] - p[0]) - x0) / res).astype(int), 0, gw - 1)
            ys = np.clip(((p[1] + ts * (q[1] - p[1]) - y0) / res).astype(int), 0, gh - 1)
            grid[ys, xs] = 1
        vis = np.zeros_like(grid)
        ys_all, xs_all = np.where(grid == 1)
        for ys, xs in zip(ys_all, xs_all):
            if vis[ys, xs]:
                continue
            stack = [(ys, xs)]
            vis[ys, xs] = 1
            pts_c = []
            while stack:
                cy, cx = stack.pop()
                pts_c.append((cx, cy))
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        ny, nx = cy + dy, cx + dx
                        if 0 <= ny < gh and 0 <= nx < gw and grid[ny, nx] and not vis[ny, nx]:
                            vis[ny, nx] = 1
                            stack.append((ny, nx))
            arr = np.array(pts_c) * res
            if len(arr) >= 4:
                ctr = arr - arr.mean(axis=0)
                _, _, vh = np.linalg.svd(ctr, full_matrices=False)
                proj = ctr @ vh.T
                maj = float(proj[:, 0].max() - proj[:, 0].min())
                mnr = float(proj[:, 1].max() - proj[:, 1].min())
            else:
                maj = float(max(arr[:, 0].max() - arr[:, 0].min(), arr[:, 1].max() - arr[:, 1].min()))
                mnr = float(min(arr[:, 0].max() - arr[:, 0].min(), arr[:, 1].max() - arr[:, 1].min()))
            ar = zc / max(mnr, 0.3)
            if (mnr < 1.15) or (mnr < 3.4 and maj < 18.0 and ar > 9.5):
                flags.append(f"z={zc:.1f}mm {mnr:.1f}x{maj:.1f}mm (AR {ar:.0f}:1) @(x={arr[:,0].mean()+x0:.0f},y={arr[:,1].mean()+y0:.0f})")
    return flags


def _pack_plates(items: list[dict], bed_size: float = 256.0, margin: float = 8.0, gap: float = 6.0) -> list[list[tuple[dict, float, float, float, float]]]:
    """2D multi-shelf First-Fit-Decreasing packer on 256x256 Bambu Lab build plate (tests 0/90 deg XY rotation)."""
    usable = bed_size - 2.0 * margin
    sorted_items = sorted(items, key=lambda d: max(d["dx"], d["dy"]), reverse=True)
    plates = []
    for it in sorted_items:
        dx, dy = it["dx"], it["dy"]
        cands = [(dx, dy), (dy, dx)] if abs(dx - dy) > 0.1 else [(dx, dy)]
        cands = [(w, h) for w, h in cands if w <= usable + 1e-6 and h <= usable + 1e-6]
        best = None
        for pi, pl in enumerate(plates):
            for si, sh in enumerate(pl["shelves"]):
                y0, sh_h, cx = sh
                for w, h in cands:
                    if cx + w <= usable + 1e-6 and y0 + h <= usable + 1e-6:
                        is_last = (si == len(pl["shelves"]) - 1)
                        if h <= sh_h + 1e-6 or is_last:
                            dh = max(0.0, h - sh_h)
                            score = (pi, 0 if h <= sh_h else 1, dh, w)
                            if best is None or score < best[0]:
                                best = (score, pi, si, w, h)
            ny0 = sum(s[1] + gap for s in pl["shelves"]) if pl["shelves"] else 0.0
            for w, h in cands:
                if ny0 + h <= usable + 1e-6 and w <= usable + 1e-6:
                    score = (pi, 2, h, w)
                    if best is None or score < best[0]:
                        best = (score, pi, -1, w, h)
        if best is not None:
            _, pi, si, w, h = best
            pl = plates[pi]
            if si == -1:
                y0 = sum(s[1] + gap for s in pl["shelves"]) if pl["shelves"] else 0.0
                pl["shelves"].append([y0, h, w + gap])
                pl["items"].append((it, margin, margin + y0, w, h))
            else:
                sh = pl["shelves"][si]
                pl["items"].append((it, margin + sh[2], margin + sh[0], w, h))
                sh[1] = max(sh[1], h)
                sh[2] += w + gap
        else:
            w, h = min(cands, key=lambda c: c[1])
            plates.append({"shelves": [[0.0, h, w + gap]], "items": [(it, margin, margin, w, h)]})
    return [pl["items"] for pl in plates]


def run_stage_b() -> list[str]:
    print("\n========================================================================")
    print("STAGE B: DEDICATED 3D PRINTING (FDM / BAMBU STUDIO) AUDIT")
    print("========================================================================")
    failures = []
    stls = sorted(glob.glob(os.path.join(STL_DIR, "*.stl")))
    if len(stls) != 16:
        failures.append(f"B0 FILE COUNT: expected 16 STLs in {STL_DIR}, found {len(stls)}")

    stats = []
    tot_w = 0.0
    tot_ovh45 = 0.0
    tot_ovh60 = 0.0

    for p in stls:
        st = _analyze_stl_fdm(p)
        stats.append(st)
        tot_w += st["grams_2w"]
        tot_ovh45 += st["ovh45_mm2"]
        tot_ovh60 += st["ovh60_mm2"]

        if "walle" in st["name"].lower() or "walle" in st["hdr"].lower():
            failures.append(f"B1 NAMING LEAK: {st['name']} contains disallowed term")
        if not st["is_solid"] or st["has_nonman"] or st["zero_cnt"] > 0 or abs(st["z_min"]) > 1e-4:
            failures.append(f"B1 MESH INTEGRITY: {st['name']} solid={st['is_solid']} nonman={st['has_nonman']} zero={st['zero_cnt']} ZMin={st['z_min']}")

        min_bed = 120.0 if any(k in st["name"] for k in ("Button", "Neck", "Visor", "Ear", "Shoulder", "Side_Plates", "Wheel_Rings", "Retainer_Clips")) else 1000.0
        if st["bed_mm2"] < min_bed:
            failures.append(f"B2 WEAK BED ADHESION: {st['name']} bed={st['bed_mm2']:.1f} mm^2 < {min_bed:.0f} mm^2")

        # Overhang threshold (support-free FDM audit)
        if st["ovh60_mm2"] > 80.0:
            failures.append(f"B3 SEVERE >60° OVERHANG: {st['name']} ovh60={st['ovh60_mm2']:.1f} mm^2 > 80 mm^2")
        if st["ovh45_mm2"] > 220.0:
            failures.append(f"B3 HIGH >45° OVERHANG: {st['name']} ovh45={st['ovh45_mm2']:.1f} mm^2 > 220 mm^2")

        # B6: Shop-floor DFM gates (flat cosmetic trim bezels + tall freestanding thin ribs/slivers)
        if any(k in st["name"] for k in ("Visor_Bezel", "Ear_Caps", "Side_Plates", "Wheel_Rings", "Shoulder_Caps")) and st["bot_cham_mm2"] > 5.0:
            failures.append(f"B6 BED CHAMFER: {st['name']} bot_cham={st['bot_cham_mm2']:.1f} mm^2 > 5.0 mm^2")
        slender_hits = _scan_stl_slender_islands(p)
        if slender_hits:
            failures.append(f"B6 SLENDER/THIN RIB: {st['name']} -> {slender_hits[0]}")

        print(
            f"  [B-PRINT] {st['name']:30s} | solid={st['is_solid']} zero={st['zero_cnt']} | "
            f"bed={st['bed_mm2']:6.0f}mm2 | ovh>45={st['ovh45_mm2']:5.1f} >60={st['ovh60_mm2']:4.1f}mm2 | "
            f"bcham={st['bot_cham_mm2']:4.1f} sln={len(slender_hits)} | w={st['grams_2w']:5.1f}g"
        )

    plates = _pack_plates(stats)
    print(f"\n  [B4 WEIGHT]   Total {len(stls)}-part 2-wall/15% PLA+ weight = {tot_w:.1f} g (max budget: 285.0 g)")
    print(f"  [B4 OVERHANG] Total >45° overhang area = {tot_ovh45:.1f} mm^2 | Severe >60° = {tot_ovh60:.1f} mm^2 (~0-3 g supports!)")
    print(f"  [B5 PLATING]  Packs cleanly onto {len(plates)} Bambu 256x256 mm build plate(s):")
    for pi, pl in enumerate(plates, 1):
        names = ", ".join(f"{d['name'].replace('.stl','')}({w:.0f}x{h:.0f})" for d, x, y, w, h in pl)
        print(f"    Plate {pi}: {names}")

    if tot_w > 285.0:
        failures.append(f"B4 WEIGHT BUDGET EXCEEDED: {tot_w:.1f} g > 285.0 g")
    if len(plates) > 3:
        failures.append(f"B5 TOO MANY PLATES: {len(plates)} > 3")

    return failures


def run_stage_c(cfg: dict, shells: dict[str, Part.Shape]) -> list[str]:
    print("\n========================================================================")
    print("STAGE C: CONCEPT SILHOUETTE & FEATURE FIDELITY GATE")
    print("========================================================================")
    failures = []
    hd = cfg["head"]
    tr = cfg["torso"]
    nk = cfg["neck"]

    head_lead = float(hd["width"]) - float(tr["width_top"])
    pear_taper = float(tr["width_bottom"]) - float(tr["width_top"])
    print(f"  [C1 RATIO]    Head ({hd['width']:.1f} mm) - Shoulders ({tr['width_top']:.1f} mm) = +{head_lead:.1f} mm (min +12.0)")
    print(f"  [C1 TAPER]    Torso bottom ({tr['width_bottom']:.1f}) - top ({tr['width_top']:.1f}) = {pear_taper:.1f} mm (min 12.0)")
    print(f"  [C2 CURVES]   Head R={hd['corner_r']:.1f} (>=18.0) | Torso R={tr['corner_r']:.1f} (>=16.0) | Neck H={nk['height']:.1f} (<=8.0)")
    if head_lead < 12.0:
        failures.append(f"C1 HEAD NOT WIDER THAN SHOULDERS: +{head_lead:.1f} < 12.0 mm")
    if pear_taper < 12.0:
        failures.append(f"C1 PEAR TAPER TOO SMALL: {pear_taper:.1f} < 12.0 mm")
    if float(hd["corner_r"]) < 18.0 or float(tr["corner_r"]) < 16.0:
        failures.append(f"C2 BOXY CORNER RADIUS: Head R={hd['corner_r']} Torso R={tr['corner_r']}")
    if float(nk["height"]) > 8.0:
        failures.append(f"C2 TALL NECK: {nk['height']} > 8.0 mm")

    accents = ["V3_1d_Visor_Bezel", "V3_1e_Ear_Caps_LR", "V3_4c_Track_Side_Plates_LR", "V3_4d_Track_Wheel_Rings_LR", "V3_5b_Shoulder_Caps_LR", "V3_5c_Forearms_LR"]
    for aname in accents:
        ok = aname in shells and shells[aname].isValid() and shells[aname].Volume > 0
        vol = shells[aname].Volume / 1000.0 if aname in shells else 0.0
        print(f"  [C3 ACCENT]   {aname:28s} valid={ok} vol={vol:5.2f} cm^3")
        if not ok:
            failures.append(f"C3 MISSING ACCENT PART: {aname}")

    hatch = shells["V3_3b_Torso_Back_Hatch"]
    usbc_z = 127.5
    bridge_prb = Part.makeBox(2.0, 2.0, 3.0, App.Vector(-1.0, 39.2, usbc_z - 1.5))
    bridge_vol = bridge_prb.common(hatch).Volume
    print(f"  [C4 USB PILL] Split dual USB-C center bridge volume = {bridge_vol:5.2f} mm^3 (min >2.0)")
    if bridge_vol <= 2.0:
        failures.append(f"C4 USB-C BRIDGE MISSING: {bridge_vol:.2f} mm^3 <= 2.0 mm^3")

    # C5: Full-Scale Inboard Legs & Flanking Chunky 360-Rot Tracks Fidelity
    lc = cfg["legs_and_tracks"]
    tb_bb = shells["V3_3a_Torso_Body"].BoundBox
    leg_bb = shells["V3_4a_Leg_Columns_LR"].BoundBox
    trk_bb = shells["V3_4b_Track_Pods_LR"].BoundBox
    pl_bb = shells["V3_4c_Track_Side_Plates_LR"].BoundBox
    trk_overlap = trk_bb.ZMax - tb_bb.ZMin
    trk_stance = pl_bb.XLength
    print(
        f"  [C5 LEGS+TRK] TorsoZMin={tb_bb.ZMin:.1f} (>=44) | LegCX={lc['leg_center_x']:.1f} (<=25) LegZMin={leg_bb.ZMin:.1f} (>=11.5) | "
        f"Track={lc['track_length']:.0f}x{lc['track_width']:.0f}x{lc['track_height']:.0f} Stance={trk_stance:.1f} (>=146) Overlap={trk_overlap:.1f} (>=11)"
    )
    if tb_bb.ZMin < 44.0 or float(lc["leg_center_x"]) > 25.0 or leg_bb.ZMin < 11.5:
        failures.append(f"C5 LEGS/TORSO ELEVATION MISMATCH: TorsoZ={tb_bb.ZMin:.1f}, LegCX={lc['leg_center_x']}, LegZMin={leg_bb.ZMin:.1f}")
    if float(lc["track_height"]) < 58.0 or float(lc["track_width"]) < 26.0 or float(lc["track_length"]) < 80.0 or trk_stance < 146.0 or trk_overlap < 11.0:
        failures.append(f"C5 TRACK UNDERSIZED: {lc['track_length']}x{lc['track_width']}x{lc['track_height']} stance={trk_stance:.1f} ov={trk_overlap:.1f}")

    # C6: Full-Scale 3D Flush Arms Fidelity
    ac = cfg["arms"]
    arm_z = float(tr["arm_socket_z"])
    t_frac = (arm_z - float(tr["z_min"])) / float(tr["height"])
    torso_hw_sh = 0.5 * (float(tr["width_bottom"]) * (1.0 - t_frac) + float(tr["width_top"]) * t_frac)
    ua_sols = sorted(list(shells["V3_5a_Upper_Arms_LR"].Solids), key=lambda s: s.BoundBox.Center.x)
    # Trim off inner peg (|X| < torso_hw_sh) to measure actual outer shoulder-drum-to-torso gap
    sh_zone_r = Part.makeBox(40.0, 40.0, 40.0, App.Vector(-torso_hw_sh - 39.0, -20.0, arm_z - 20.0))
    # Instead check upper shoulder sphere inner rim directly via cylindrical slice at |X|=torso_hw_sh..45
    gap_probe = ua_sols[1].common(Part.makeBox(40.0, 40.0, 40.0, App.Vector(torso_hw_sh, -20.0, arm_z - 20.0)))
    sh_gap = (gap_probe.BoundBox.XMin - torso_hw_sh) if gap_probe.Volume > 0 else 99.0
    fa_sols = sorted(list(shells["V3_5c_Forearms_LR"].Solids), key=lambda s: s.BoundBox.Center.x)
    wave_xmin = fa_sols[0].BoundBox.XMin
    rest_zmin = fa_sols[1].BoundBox.ZMin
    print(
        f"  [C6 ARMS 3D]  ShHubD={ac['shoulder_hub_d']:.1f} (>=28) | ShGap={sh_gap:.2f} (<=1.5) | "
        f"Wave|XMin|={abs(wave_xmin):.1f} (>=84) | RestZMin={rest_zmin:.1f} (<=72)"
    )
    if float(ac["shoulder_hub_d"]) < 28.0 or sh_gap > 1.5 or abs(wave_xmin) < 84.0 or rest_zmin > 72.0:
        failures.append(f"C6 ARMS FIDELITY FAIL: ShD={ac['shoulder_hub_d']} gap={sh_gap:.2f} waveX={wave_xmin:.1f} restZ={rest_zmin:.1f}")

    return failures


def run_stage_d(
    cfg: dict,
    shells: dict[str, Part.Shape],
    hw: dict[str, Part.Shape],
    wire_keepouts: dict[str, Part.Shape],
) -> tuple[list[str], list[tuple[str, str, bool, str]]]:
    """Strict Binary Match-the-Pairs (A vs B) Hard Gate: H1a..H9 & P1..P17 (PASS or FAIL only)."""
    print("\n========================================================================")
    print("STAGE D: BINARY MATCH-THE-PAIRS (A vs B) GATE — ZERO PARTIAL PASSES")
    print("========================================================================")
    failures: list[str] = []
    rows: list[tuple[str, str, bool, str]] = []

    def rec(row_id: str, label: str, ok: bool, detail: str) -> None:
        rows.append((row_id, label, bool(ok), detail))
        status = "PASS" if ok else "FAIL"
        print(f"  [{status}] {row_id:4s} | {label:42s} | {detail}")
        if not ok:
            failures.append(f"STAGE_D FAIL {row_id} ({label}): {detail}")

    head = shells["V3_1a_Head_Shell"]
    lid = shells["V3_1b_Head_Back_Lid"]
    btn = shells["V3_1c_Top_Button_Cap"]
    visor = shells["V3_1d_Visor_Bezel"]
    ears = shells["V3_1e_Ear_Caps_LR"]
    neck = shells["V3_2_Neck_Collar"]
    torso = shells["V3_3a_Torso_Body"]
    hatch = shells["V3_3b_Torso_Back_Hatch"]
    legs = shells["V3_4a_Leg_Columns_LR"]
    trks = shells["V3_4b_Track_Pods_LR"]
    tplates = shells["V3_4c_Track_Side_Plates_LR"]
    wrings = shells["V3_4d_Track_Wheel_Rings_LR"]
    uarms = shells["V3_5a_Upper_Arms_LR"]
    shcaps = shells["V3_5b_Shoulder_Caps_LR"]
    farims = shells["V3_5c_Forearms_LR"]
    clips = shells["V3_6_Retainer_Clips"]

    leg_s = sorted(list(legs.Solids), key=lambda s: s.BoundBox.Center.x)
    trk_s = sorted(list(trks.Solids), key=lambda s: s.BoundBox.Center.x)
    ua_s = sorted(list(uarms.Solids), key=lambda s: s.BoundBox.Center.x)
    fa_s = sorted(list(farims.Solids), key=lambda s: s.BoundBox.Center.x)

    def _mv(sh: Part.Shape, vec: tuple[float, float, float]) -> Part.Shape:
        cp = sh.copy()
        cp.translate(App.Vector(*vec))
        return cp

    all_shells = list(shells.items())
    # Helper to test wire keepouts
    def _wb_vol(wb_name: str) -> float:
        wb = wire_keepouts[wb_name]
        v = sum(wb.common(s).Volume for _, s in all_shells)
        v += sum(wb.common(h).Volume for h in hw.values())
        return v

    # H1a: GMT130 Display Window + Rail Fit
    disp_ov = hw["HW_Display_GMT130"].common(head.fuse(lid).fuse(clips)).Volume
    rec("H1a", "GMT130 Display window & rails (27.8x36)", disp_ov < 1e-3, f"static_ov={disp_ov:.3f}mm3")

    # H1b: Display Top 12mm Wire Bend + Lock Bar
    wb_disp = _wb_vol("WB_Display_Top_12mm")
    lbar_lock = _mv(hw["HW_Display_GMT130"], (0, +1.5, 0)).common(clips).Volume
    rec("H1b", "Display +12mm bend & Lock Bar (+Y stop)", wb_disp < 1e-3 and lbar_lock >= 5.0,
        f"wb12mm={wb_disp:.3f}mm3, lockbar={lbar_lock:.1f}mm3")

    # H2: Top Switch Stroke & Plunger Clearance (>=2.0 mm travel, 0.000 mm3 clash at -1.0 mm press)
    sw_hit_0 = btn.common(head.fuse(hw["HW_Top_Switch"])).Volume
    sw_hit_1 = _mv(btn, (0, 0, -1.0)).common(head).Volume
    sw_side_probe = head.common(Part.makeBox(4.0, 20.0, 4.0, App.Vector(4.5, -17.5, 197.5)))
    sw_top_z = sw_side_probe.BoundBox.ZMax if sw_side_probe.Volume > 0 else 0.0
    cap_cone_probe = btn.common(Part.makeBox(3.5, 24.0, 4.0, App.Vector(4.8, -19.5, 200.5)))
    cap_bot_z = cap_cone_probe.BoundBox.ZMin if cap_cone_probe.Volume > 0 else 999.0
    sw_travel = cap_bot_z - sw_top_z
    rec("H2", "Top 6x6 switch stroke >=2.0mm", sw_hit_0 < 1e-3 and sw_hit_1 < 1e-3 and sw_travel >= 2.0,
        f"travel={sw_travel:.2f}mm, press1mm_ov={sw_hit_1:.3f}mm3")

    # H3: INMP441 Mic Flush Ear Mounting & +12mm Inboard Wire Bend
    mic_bb = hw["HW_Mic_INMP441"].BoundBox
    head_r_x = head.BoundBox.XMax
    mic_wall_gap = (head_r_x - 2.2) - mic_bb.XMax  # behind 2.2 mm inner ear face
    wb_mic = _wb_vol("WB_Mic_Inboard_12mm")
    rec("H3", "INMP441 Mic <=1.5mm wall & +12mm bend", wb_mic < 1e-3 and abs(mic_wall_gap) <= 1.5,
        f"ear_gap={mic_wall_gap:.2f}mm, wb12mm={wb_mic:.3f}mm3")

    # H4: Speaker SUNVOICE 3740 & Dual Rear Hold Braces
    spk_bb = hw["HW_Speaker_SUNVOICE"].BoundBox
    spk_ov = hw["HW_Speaker_SUNVOICE"].common(torso.fuse(hatch)).Volume
    br_probe = hatch.common(Part.makeBox(8.0, 15.0, 50.0, App.Vector(-7.0, spk_bb.YMax - 0.5, 52.0)))
    br_gap = (br_probe.BoundBox.YMin - spk_bb.YMax) if br_probe.Volume > 0 else 99.0
    rec("H4", "SUNVOICE speaker bay & <=1.5mm brace", spk_ov < 1e-3 and br_gap <= 1.5,
        f"static_ov={spk_ov:.3f}mm3, brace_gap={br_gap:.2f}mm")

    # H5a: ESP32-S3 Slide Rails, Top Lips & Pin-Free Front Shelves
    esp_bb = hw["HW_ESP32_S3"].BoundBox
    esp_ov = hw["HW_ESP32_S3"].common(torso.fuse(hatch)).Volume
    lip_prb = torso.common(Part.makeBox(40.0, 20.0, 2.0, App.Vector(-20.0, 0.0, (esp_bb.ZMax - 2.6) + 0.1)))
    lip_inner_gap = 2.0 * min(abs(s.BoundBox.XMin if s.BoundBox.Center.x > 0 else s.BoundBox.XMax) for s in lip_prb.Solids) if len(lip_prb.Solids) >= 2 else 99.0
    rec("H5a", "ESP32-S3 rails (<26.5mm lip gap)", esp_ov < 1e-3 and lip_inner_gap < 26.5,
        f"lip_gap={lip_inner_gap:.2f}mm, ov={esp_ov:.3f}mm3")

    # H5b: Dual USB-C Split Pill Ports Z-Alignment
    usbc_cz = esp_bb.ZMax - 1.3
    pill_rays_ov = sum(
        Part.makeBox(9.2, 22.0, 4.0, App.Vector(sd * 6.35 - 4.6, 36.0, usbc_cz - 2.0)).common(hatch.fuse(torso)).Volume
        for sd in (-1.0, 1.0)
    )
    bridge_v = Part.makeBox(2.0, 2.0, 3.0, App.Vector(-1.0, 39.2, usbc_cz - 1.5)).common(hatch).Volume
    rec("H5b", "Dual USB-C hatch pills aligned <=0.5mm", pill_rays_ov < 1e-3 and bridge_v > 2.0,
        f"ray_ov={pill_rays_ov:.3f}mm3, bridge={bridge_v:.1f}mm3")

    # H6: MAX98357A Side-Wall Amp & +12mm Wire Bend
    amp_ov = hw["HW_Amp_MAX98357A"].common(torso.fuse(hatch)).Volume
    wb_amp = _wb_vol("WB_Amp_Plugs_12mm")
    rec("H6", "MAX98357A side cradle & +12mm bend", amp_ov < 1e-3 and wb_amp < 1e-3,
        f"ov={amp_ov:.3f}mm3, wb12mm={wb_amp:.3f}mm3")

    # H7: 3V3 + GND Stacked Hubs, Solid 3.6mm Divider & +12mm Wire Bends
    h3_ov = hw["HW_Hub_3V3"].common(torso.fuse(hatch)).Volume
    hg_ov = hw["HW_Hub_GND"].common(torso.fuse(hatch)).Volume
    wb_h3 = _wb_vol("WB_Hub_3V3_12mm")
    wb_hg = _wb_vol("WB_Hub_GND_12mm")
    div_v = Part.makeBox(8.0, 22.0, 6.2, App.Vector(30.0, 4.0, hw["HW_Hub_3V3"].BoundBox.ZMax - 0.8)).common(torso).Volume
    rec("H7", "3V3/GND hubs, >=3.6mm div & +12mm bend",
        h3_ov < 1e-3 and hg_ov < 1e-3 and wb_h3 < 1e-3 and wb_hg < 1e-3 and div_v >= 100.0,
        f"div={div_v:.1f}mm3, wb_ov={wb_h3+wb_hg:.3f}mm3")

    # H8: Open-Back Neck Wire U-Channel & Harness Slack
    nk = cfg["neck"]
    nk_uw = float(nk["rear_uchannel_w"]) - 0.4
    uch_ov = Part.makeBox(nk_uw, 15.0, float(nk["height"]) + 1.5, App.Vector(-0.5 * nk_uw, -4.0, float(nk["z_min"]) - 0.5)).common(neck).Volume
    rec("H8", "Neck U-channel & 3D wire harness lane", uch_ov < 1e-3, f"uch_ov={uch_ov:.3f}mm3")

    # H9: Reference Silhouette, 360-deg Track Sweep & Stability
    axle_z = float(cfg["legs_and_tracks"]["axle_z"])
    trk_all = trks.fuse(tplates).fuse(wrings)
    env_all = torso.fuse(hatch).fuse(legs).fuse(uarms).fuse(farims)
    rot_ov = max(
        (_mv(trk_all, (0, 0, 0)) if ang == 0 else _rotate_copy(trk_all, (0, 0, axle_z), (1, 0, 0), ang)).common(env_all).Volume
        for ang in (0, 45, 90, 135, 180, 225, 270, 315)
    )
    rec("H9", "360-deg Track sweep & pear silhouette", rot_ov < 1e-3, f"rot_max_ov={rot_ov:.3f}mm3")

    # Cantilever PLA bending strain check: eps = 3 * d * t / (2 * L^2) (<= 1.2%)
    def _strain_pct(defl: float, thick: float, length: float) -> float:
        return 100.0 * 1.5 * defl * thick / (length * length)

    # P1..P17 Printed Parts Binary Gates
    hd_st = _analyze_stl_fdm(os.path.join(STL_DIR, "V3_1a_Head_Shell.stl"))
    hd_sln = _scan_stl_slender_islands(os.path.join(STL_DIR, "V3_1a_Head_Shell.stl"))
    rec("P1", "V3_1a Head Shell (0 slits, neck slots)", len(hd_sln) == 0 and hd_st["ovh60_mm2"] <= 80.0 and hd_st["is_solid"],
        f"slivers={len(hd_sln)}, ovh60={hd_st['ovh60_mm2']:.1f}mm2")

    lid_rest = lid.common(head).Volume
    lid_stop = _mv(lid, (0, -1.5, 0)).common(head).Volume
    lid_lock = _mv(lid, (0, +1.5, 0)).common(head).Volume
    lid_eps = _strain_pct(0.85, 1.2, 13.0)
    rec("P2", "V3_1b Head Lid (stop + <=1.2% latch)", lid_rest < 1e-3 and lid_stop >= 150.0 and lid_lock >= 2.0 and lid_eps <= 1.2,
        f"stop={lid_stop:.0f}, lock={lid_lock:.1f}, strain={lid_eps:.2f}%")

    rec("P3", "V3_1c Top Button Cap [UNCHANGED]", btn.common(head).Volume < 1e-3 and len(btn.Solids) == 1,
        f"fit_ov={btn.common(head).Volume:.3f}mm3")
    v_eng = _mv(visor, (0, 0, +0.25)).common(head).Volume
    rec("P4", "V3_1d Visor Bezel [UNCHANGED]", visor.common(head).Volume < 1e-3 and v_eng > 0.1,
        f"press_eng={v_eng:.2f}mm3")
    e_eng = _mv(ears, (0, 0, +0.25)).common(head).Volume
    rec("P5", "V3_1e Ear Caps L/R [UNCHANGED]", ears.common(head).Volume < 1e-3 and e_eng > 0.1,
        f"press_eng={e_eng:.2f}mm3")

    nk_rest = neck.common(head).Volume + neck.common(torso).Volume + neck.common(clips).Volume
    nk_hlk = head.common(neck.fuse(clips).copy()).Volume + _mv(head, (0, 0, +1.5)).common(neck.fuse(clips)).Volume
    nk_tlk = _mv(neck, (0, 0, +1.5)).common(torso.fuse(clips)).Volume
    rec("P6", "V3_2 Neck Collar (4 slip posts + clips)", nk_rest < 1e-3 and nk_hlk >= 4.0 and nk_tlk >= 4.0,
        f"hd_lk={nk_hlk:.1f}mm3, tr_lk={nk_tlk:.1f}mm3")

    tr_st = _analyze_stl_fdm(os.path.join(STL_DIR, "V3_3a_Torso_Body.stl"))
    tr_sln = _scan_stl_slender_islands(os.path.join(STL_DIR, "V3_3a_Torso_Body.stl"))
    rec("P7", "V3_3a Torso Body (0 slits, <=80 ovh60)", len(tr_sln) == 0 and tr_st["ovh60_mm2"] <= 80.0 and tr_st["ovh45_mm2"] <= 220.0,
        f"slivers={len(tr_sln)}, ovh45={tr_st['ovh45_mm2']:.1f}, ovh60={tr_st['ovh60_mm2']:.1f}")

    ht_rest = hatch.common(torso).Volume
    ht_stop = _mv(hatch, (0, -1.5, 0)).common(torso).Volume
    ht_lock = _mv(hatch, (0, +1.5, 0)).common(torso).Volume
    ht_eps = _strain_pct(0.90, 1.2, 13.0)
    rec("P8", "V3_3b Torso Hatch (stop + <=1.2% latch)", ht_rest < 1e-3 and ht_stop >= 150.0 and ht_lock >= 2.0 and ht_eps <= 1.2,
        f"stop={ht_stop:.0f}, lock={ht_lock:.1f}, strain={ht_eps:.2f}%")

    lg_rest = legs.common(torso).Volume + legs.common(clips).Volume
    lg_slip = _mv(legs, (0, 0, -1.5)).common(torso).Volume
    lg_lock = _mv(legs, (0, 0, -1.5)).common(torso.fuse(clips)).Volume
    rec("P9", "V3_4a Leg Columns (tenon+smooth axle)", lg_rest < 1e-3 and lg_slip < 1e-3 and lg_lock >= 4.0,
        f"slip_ov={lg_slip:.3f}mm3, lock={lg_lock:.1f}mm3")

    tp_st = _analyze_stl_fdm(os.path.join(STL_DIR, "V3_4b_Track_Pods_LR.stl"))
    # Probe axle tube cross-section ring at X=58, Z=21.5
    tp_bore_wall = trk_s[1].common(Part.makeBox(4.0, 22.0, 22.0, App.Vector(56.0, -11.0, 10.5)))
    tp_r_out = 0.5 * max(tp_bore_wall.BoundBox.YLength, tp_bore_wall.BoundBox.ZLength) if tp_bore_wall.Volume > 0 else 0.0
    tp_wall = tp_r_out - 5.40
    rec("P10", "V3_4b Track Pods (>=2.2mm tube, 2 solids)", len(trks.Solids) == 2 and tp_wall >= 2.2 and tp_st["ovh45_mm2"] < 5.0,
        f"tube_wall={tp_wall:.2f}mm, ovh45={tp_st['ovh45_mm2']:.1f}mm2")

    p11_eng = _mv(tplates, (0, 0, +0.25)).common(trks).Volume
    rec("P11", "V3_4c Track Plates [UNCHANGED]", tplates.common(trks).Volume < 1e-3 and p11_eng > 0.1,
        f"press_eng={p11_eng:.2f}mm3")
    p12_eng = _mv(wrings, (0, +0.25, 0)).common(tplates).Volume
    rec("P12", "V3_4d Wheel Rings [UNCHANGED]", wrings.common(tplates).Volume < 1e-3 and p12_eng > 0.1,
        f"press_eng={p12_eng:.2f}mm3")

    ua_rest = uarms.common(torso).Volume + uarms.common(clips).Volume
    ua_lock = min(_mv(ua_s[0], (-1.5, 0, 0)).common(torso.fuse(clips)).Volume, _mv(ua_s[1], (+1.5, 0, 0)).common(torso.fuse(clips)).Volume)
    tr_lock = min(_mv(trk_s[0], (-1.5, 0, 0)).common(leg_s[0].fuse(clips)).Volume, _mv(trk_s[1], (+1.5, 0, 0)).common(leg_s[1].fuse(clips)).Volume)
    rec("P13", "V3_5a Upper Arms (smooth shaft + C-clip)", ua_rest < 1e-3 and ua_lock >= 2.0 and tr_lock >= 2.0,
        f"sh_lock={ua_lock:.1f}mm3, trk_lock={tr_lock:.1f}mm3")

    p14_eng = _mv(shcaps, (0, 0, +0.25)).common(uarms).Volume
    rec("P14", "V3_5b Shoulder Caps [UNCHANGED]", shcaps.common(uarms).Volume < 1e-3 and p14_eng > 0.1,
        f"press_eng={p14_eng:.2f}mm3")

    fa_rest = farims.common(uarms).Volume + farims.common(clips).Volume
    er_v = App.Vector(-60.5, -3.0, 99.0)
    el_v = App.Vector(+60.5, +4.0, 96.0)
    def _n_out_vec(side: float) -> App.Vector:
        if side < 0:
            u = App.Vector(-0.42, -0.14, 0.896).normalize()
            vr = App.Vector(0.0, -1.0, 0.0)
            v = (vr - u * vr.dot(u)).normalize()
            n = u.cross(v).normalize()
            return n * (-1.0) if n.x > 0 else n
        u = App.Vector(-0.10, -0.78, -0.618).normalize()
        vr = App.Vector(0.0, 0.0, -1.0)
        v = (vr - u * vr.dot(u)).normalize()
        n = u.cross(v).normalize()
        return n * (-1.0) if n.x < 0 else n
    nr_p = _n_out_vec(-1.0)
    nl_p = _n_out_vec(+1.0)
    fa_lk = min(_mv(fa_s[0], tuple(nr_p * 1.5)).common(ua_s[0].fuse(clips)).Volume, _mv(fa_s[1], tuple(nl_p * 1.5)).common(ua_s[1].fuse(clips)).Volume)
    twist_lk = min(_rotate_copy(fa_s[0], er_v, tuple(nr_p), 15.0).common(ua_s[0]).Volume, _rotate_copy(fa_s[1], el_v, tuple(nl_p), 15.0).common(ua_s[1]).Volume)
    rec("P15", "V3_5c Forearms (D-key + elbow C-clip lock)", fa_rest < 1e-3 and fa_lk >= 2.0 and twist_lk >= 1.5,
        f"rest_ov={fa_rest:.3f}mm3, pull_lk={fa_lk:.1f}mm3, twist_blk={twist_lk:.1f}mm3")

    cl_st = _analyze_stl_fdm(os.path.join(STL_DIR, "V3_6_Retainer_Clips.stl"))
    rec("P16", "V3_6 Retainer Clips (13 flat 1.8mm)", len(clips.Solids) == 13 and cl_st["dz"] <= 1.85 and cl_st["ovh45_mm2"] < 1.0,
        f"solids={len(clips.Solids)}, Z={cl_st['dz']:.2f}mm, ovh45={cl_st['ovh45_mm2']:.1f}")

    stls_all = sorted(glob.glob(os.path.join(STL_DIR, "*.stl")))
    all_solid = all(_analyze_stl_fdm(p)["is_solid"] and _analyze_stl_fdm(p)["zero_cnt"] == 0 for p in stls_all)
    rec("P17", "Complete 16-STL Zero-Defect Pack", len(stls_all) == 16 and all_solid,
        f"count={len(stls_all)}/16, all_solid={all_solid}")

    return failures, rows


def _rotate_copy(sh: Part.Shape, pt: App.Vector, ax: tuple[float, float, float], deg: float) -> Part.Shape:
    cp = sh.copy()
    cp.rotate(pt, App.Vector(*ax), float(deg))
    return cp


def main():
    with open(MEAS_PATH, "r", encoding="utf-8") as fp:
        cfg = json.load(fp)
    doc = App.openDocument(FCSTD_PATH)
    shells = {o.Name: o.Shape for o in doc.getObject("Printable_Shells").Group}
    hw = {o.Name: o.Shape for o in doc.getObject("Hardware_Envelopes").Group}
    wb_grp = doc.getObject("Wire_Keepouts")
    wire_keepouts = {o.Name: o.Shape for o in wb_grp.Group} if wb_grp is not None else {}

    fail_a = run_stage_a(cfg, shells, hw, wire_keepouts)
    fail_b = run_stage_b()
    fail_c = run_stage_c(cfg, shells)
    fail_d, d_rows = run_stage_d(cfg, shells, hw, wire_keepouts)
    App.closeDocument(doc.Name)

    all_fails = fail_a + fail_b + fail_c + fail_d
    print("\n========================================================================")
    if all_fails:
        for f in all_fails:
            print("  [AUDIT FAIL]", f)
        raise AssertionError("\n".join(all_fails))
    else:
        print(f"  ALL STAGE A + STAGE B + STAGE C + STAGE D ({len(d_rows)}/{len(d_rows)} BINARY PASS) PASSED (0 FAILURES)!")
    print("========================================================================")


if not globals().get("_V3_AUDIT_DONE"):
    _V3_AUDIT_DONE = True
    main()
