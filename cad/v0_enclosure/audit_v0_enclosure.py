#!/usr/bin/env python3
"""
Zero-Mercy 4-Stage Strict Binary Audit for Robo V0-Rev2 (c:/Robo/cad/v0_enclosure/)
===================================================================================
Part 1 (H1a..H7, P1..P4 : 13 rows): Hardware fit, 12mm bend, DFM overhangs, slender ribs, 1-plate
Part 2 (R1..R6          :  6 rows): Strict A-vs-B Rods/Clips/Button (static, insert sweep, 6-axis)
Part 3 (D1..D8          :  8 rows): Stricter HW-vs-Parts (+Z drop-in sweep + 6-axis retention)
Part 4 (I1              :  1 row ): Full Interlock Audit (Top Cover 6-axis lock w/ Side Keys)
Total  : 28/28 Binary PASS/FAIL (0 FAILURES, 0 'partial')
"""

from __future__ import annotations

import builtins
import json
import math
import os
import struct
import sys

try:
    sys.stdout.reconfigure(line_buffering=True)
except Exception:
    pass

import FreeCAD as App
import Mesh

builtins._V0_NO_AUTO_MAIN = True
import build_v0_enclosure as b

HERE = os.path.dirname(os.path.abspath(globals().get("__file__", r"c:\Robo\cad\v0_enclosure\audit_v0_enclosure.py")))
FCSTD_PATH = os.path.join(HERE, "robo_v0_enclosure.FCStd")
CFG_PATH = os.path.join(HERE, "measurements.json")
STL_DIR = os.path.join(HERE, "stl")


def _tx(sh, dx=0.0, dy=0.0, dz=0.0):
    cp = sh.copy()
    cp.translate(App.Vector(dx, dy, dz))
    return cp


def _stl_overhang_stats(stl_path: str) -> tuple[float, float, float]:
    with open(stl_path, "rb") as fp:
        fp.read(80)
        n = struct.unpack("<I", fp.read(4))[0]
        raw = fp.read(n * 50)
    cos45, cos60 = 0.70710678, 0.86602540
    ov45 = ov60 = vol6 = 0.0
    for i in range(n):
        _, _, _, x0, y0, z0, x1, y1, z1, x2, y2, z2 = struct.unpack_from("<12f", raw, i * 50)
        ux, uy, uz = x1 - x0, y1 - y0, z1 - z0
        vx, vy, vz = x2 - x0, y2 - y0, z2 - z0
        cx, cy, cz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        mag = math.sqrt(cx * cx + cy * cy + cz * cz)
        area = 0.5 * mag
        if area > 1e-10:
            nz = cz / mag
            if (z0 + z1 + z2) / 3.0 > 0.35:
                if nz < -cos45:
                    ov45 += area
                if nz < -cos60:
                    ov60 += area
        vol6 += x0 * (y1 * z2 - z1 * y2) - y0 * (x1 * z2 - z1 * x2) + z0 * (x1 * y2 - y1 * x2)
    return ov45, ov60, abs(vol6) / 6000.0


def _est_grams(stl_path: str) -> float:
    with open(stl_path, "rb") as fp:
        fp.read(80)
        n = struct.unpack("<I", fp.read(4))[0]
        raw = fp.read(n * 50)
    tot = vol6 = 0.0
    for i in range(n):
        _, _, _, x0, y0, z0, x1, y1, z1, x2, y2, z2 = struct.unpack_from("<12f", raw, i * 50)
        ux, uy, uz = x1 - x0, y1 - y0, z1 - z0
        vx, vy, vz = x2 - x0, y2 - y0, z2 - z0
        cx, cy, cz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        tot += 0.5 * math.sqrt(cx * cx + cy * cy + cz * cz)
        vol6 += x0 * (y1 * z2 - z1 * y2) - y0 * (x1 * z2 - z1 * x2) + z0 * (x1 * y2 - y1 * x2)
    vol_cm3, area_cm2 = abs(vol6) / 6000.0, tot / 100.0
    t_eff = (2.0 * vol_cm3 / area_cm2) if area_cm2 > 0 else 0.0
    eff = vol_cm3 * 0.96 if t_eff <= 0.16 else min(vol_cm3, area_cm2 * 0.0736) + max(0.0, vol_cm3 - min(vol_cm3, area_cm2 * 0.0736)) * 0.15
    return eff * 1.24


def _scan_stl_slender_islands(path: str, res: float = 0.35) -> list[str]:
    import numpy as np
    with open(path, "rb") as fp:
        fp.read(80)
        n = struct.unpack("<I", fp.read(4))[0]
        v = np.frombuffer(fp.read(n * 50), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"]
    h_tot = float(v[:, :, 2].max())
    z0, z1, z2 = v[:, 0, 2], v[:, 1, 2], v[:, 2, 2]
    mn_z, mx_z = np.minimum(np.minimum(z0, z1), z2), np.maximum(np.maximum(z0, z1), z2)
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
        gw, gh = int(math.ceil((x1 - x0) / res)) + 2, int(math.ceil((y1 - y0) / res)) + 2
        grid = np.zeros((gh, gw), dtype=np.uint8)
        for iy in range(gh):
            yc = y0 + (iy + 0.5) * res
            xs_cross = []
            for p, q in segs:
                py, qy = p[1], q[1]
                if (py <= yc < qy) or (qy <= yc < py):
                    xs_cross.append(p[0] + ((yc - py) / (qy - py)) * (q[0] - p[0]))
            if len(xs_cross) >= 2:
                xs_cross.sort()
                for k in range(0, len(xs_cross) - 1, 2):
                    ix0 = max(0, int(math.floor((xs_cross[k] - x0) / res)))
                    ix1 = min(gw, int(math.ceil((xs_cross[k + 1] - x0) / res)))
                    if ix1 > ix0:
                        grid[iy, ix0:ix1] = 1
        vis = np.zeros_like(grid)
        for ys, xs in zip(*np.where(grid == 1)):
            if vis[ys, xs]:
                continue
            stack, pts_c = [(ys, xs)], []
            vis[ys, xs] = 1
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
                maj, mnr = float(proj[:, 0].max() - proj[:, 0].min()), float(proj[:, 1].max() - proj[:, 1].min())
            else:
                maj = float(max(arr[:, 0].max() - arr[:, 0].min(), arr[:, 1].max() - arr[:, 1].min()))
                mnr = float(min(arr[:, 0].max() - arr[:, 0].min(), arr[:, 1].max() - arr[:, 1].min()))
            ar = zc / max(mnr, 0.3)
            if mnr < 1.80:
                flags.append(f"z={zc:.1f}mm thin {mnr:.2f}x{maj:.1f}mm")
            elif mnr < 2.2 and maj < 6.0 and ar > 20.0:
                flags.append(f"z={zc:.1f}mm slender {mnr:.2f}x{maj:.1f}mm (AR {ar:.0f}:1)")
    return flags


def run_audit() -> None:
    with open(CFG_PATH, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    d = b.build_design_data(cfg)

    doc = App.openDocument(FCSTD_PATH)
    tray = doc.getObject("V0_1_Main_Tray").Shape
    cover = doc.getObject("V0_2_Top_Cover").Shape
    rods_comp = doc.getObject("V0_3_Rods_Clips_And_Button").Shape

    hw = {k: doc.getObject(k).Shape for k in [
        "HW_Speaker_3740", "HW_Display_GMT130", "HW_Top_Switch", "HW_Mic_INMP441",
        "HW_Power_Hub_GND", "HW_Power_Hub_3V3", "HW_ESP32_S3", "HW_Amp_MAX98357A",
    ]}
    wb = {k: doc.getObject(k).Shape for k in [
        "WB_Display_12mm", "WB_Mic_12mm", "WB_Hub_GND_12mm",
        "WB_Hub_3V3_12mm", "WB_ESP32_12mm", "WB_Amp_12mm",
    ]}

    rods = b.build_rods_clips_and_button(d)
    disp_rod = rods["Display_Support_Rod"]
    mic_rod = rods["Mic_Support_Rod"]
    wire_plug = rods["Speaker_Wire_Seal_Plug"]
    btn_cap = rods["Top_Button_Cap"]
    key_l = rods["Lock_Key_Left"]
    key_r = rods["Lock_Key_Right"]

    rows = []

    def add_row(rid: str, pair: str, ok: bool, detail: str) -> None:
        rows.append((rid, pair, ok, detail))

    # =========================================================================
    # PART 1: CORE FIT, WIRE BEND & DFM CHECKS (H1a..H7, P1..P4)
    # =========================================================================
    ov_dp = b.intersect_vol(tray, hw["HW_Display_GMT130"]) + b.intersect_vol(disp_rod, hw["HW_Display_GMT130"])
    win_ray = b.make_box_c(d["display"]["cx"], d["box"]["y0"], d["display"]["cz"],
                           d["display"]["win_w"] - 0.2, 8.0, d["display"]["win_h"] - 0.2)
    ov_win = b.intersect_vol(tray, win_ray)
    add_row("H1a", "FRONT GMT130 Display window (24.4x24.4) & rails",
            ov_dp < 0.01 and ov_win < 0.01,
            f"static={ov_dp:.3f}mm3, win_clr={ov_win:.3f}mm3")

    ov_dp_wb = b.intersect_vol(tray, wb["WB_Display_12mm"]) + b.intersect_vol(disp_rod, wb["WB_Display_12mm"])
    rod_tray_stop = b.intersect_vol(tray, _tx(disp_rod, dy=+1.5))
    dp_rod_stop = b.intersect_vol(disp_rod, _tx(hw["HW_Display_GMT130"], dy=+2.0))
    add_row("H1b", "Display +12mm bend & Top-Bridged Display Rod (+Y stop)",
            ov_dp_wb < 0.01 and b.intersect_vol(tray, disp_rod) < 0.01 and rod_tray_stop > 15.0 and dp_rod_stop > 30.0,
            f"wb12={ov_dp_wb:.3f}, rod_stop={rod_tray_stop:.1f}, disp_stop={dp_rod_stop:.1f}mm3")

    sw_cap_down_2mm = b.intersect_vol(tray, _tx(btn_cap, dz=-2.0))
    sw_cap_up_stop = b.intersect_vol(cover, _tx(btn_cap, dz=+1.8))
    sw_bot_stop = b.intersect_vol(tray, _tx(hw["HW_Top_Switch"], dz=-1.5))
    add_row("H2", "TOP 6x6 Switch Tower >=2.0mm stroke & cap stops",
            sw_cap_down_2mm < 0.01 and sw_cap_up_stop > 100.0 and sw_bot_stop > 30.0,
            f"press2mm={sw_cap_down_2mm:.3f}, up_stop={sw_cap_up_stop:.1f}, bot_stop={sw_bot_stop:.1f}")

    wall_t = d["mic"]["wall_t"]
    ov_mc = b.intersect_vol(tray, hw["HW_Mic_INMP441"]) + b.intersect_vol(tray, wb["WB_Mic_12mm"])
    mc_rod_stop = b.intersect_vol(tray, _tx(mic_rod, dy=+1.5))
    mc_pcb_stop = b.intersect_vol(mic_rod, _tx(hw["HW_Mic_INMP441"], dy=+2.0))
    add_row("H3", "FRONT INMP441 Mic <=1.5mm wall, +12mm bend & U-Rod",
            wall_t <= 1.5 and ov_mc < 0.01 and mc_rod_stop > 15.0 and mc_pcb_stop > 10.0,
            f"wall={wall_t:.2f}mm, wb12={ov_mc:.3f}, rod_stop={mc_rod_stop:.1f}, pcb_stop={mc_pcb_stop:.1f}")

    ov_sp = b.intersect_vol(tray, hw["HW_Speaker_3740"]) + b.intersect_vol(wire_plug, hw["HW_Speaker_3740"])
    sp_in_stop = b.intersect_vol(tray, _tx(hw["HW_Speaker_3740"], dy=-2.0))
    div_blk = b.make_box(d["speaker"]["divider_x0"], 11.0, 4.0, d["speaker"]["divider_x0"] + 2.0, 45.0, 57.0)
    front_blk = b.make_box(-50.0, 9.8, 4.0, +2.5, 12.0, 51.0)
    seal_vol = b.intersect_vol(tray, div_blk) + b.intersect_vol(tray, front_blk)
    plug_static = b.intersect_vol(tray, wire_plug) + b.intersect_vol(cover, wire_plug)
    plug_out_stop = b.intersect_vol(tray, _tx(wire_plug, dy=+1.5))
    flat_wire_ray = b.make_box(-5.2, 6.0, 52.2, -1.0, 15.0, 54.2)
    wire_ray_ov = b.intersect_vol(tray, flat_wire_ray) + b.intersect_vol(wire_plug, flat_wire_ray)
    add_row("H4", "BACK Sealed Speaker Chamber & Flat-Wire Plug",
            ov_sp < 0.01 and sp_in_stop > 500.0 and seal_vol > 8800.0 and plug_static < 0.01 and plug_out_stop > 15.0 and wire_ray_ov < 0.01,
            f"ov={ov_sp:.3f}, stop={sp_in_stop:.0f}, seal={seal_vol:.0f}mm3, flat_wire_ov={wire_ray_ov:.3f}")

    ov_es = b.intersect_vol(tray, hw["HW_ESP32_S3"]) + b.intersect_vol(tray, wb["WB_ESP32_12mm"]) + b.intersect_vol(cover, wb["WB_ESP32_12mm"])
    es_stop = b.intersect_vol(tray, _tx(hw["HW_ESP32_S3"], dy=-2.0))
    add_row("H5a", "RIGHT-BACK ESP32-S3 bay, nub clearance & +12mm bend",
            ov_es < 0.01 and es_stop > 5.0,
            f"ov+wb={ov_es:.3f}, plug_stop={es_stop:.1f}mm3")

    es = d["esp32"]
    rays = [b.make_box_c(es["xc"] + sgn * 0.5 * es["pitch"], d["box"]["y1"] + 4.0, es["usbc_cz"],
                         es["usbc_w"], 12.0, es["usbc_h"]) for sgn in (-1.0, +1.0)]
    ov_usb = sum(b.intersect_vol(tray, r) for r in rays)
    bridge = b.make_box(es["xc"] - 0.8, d["box"]["iy1"], es["usbc_cz"] - 2.0,
                        es["xc"] + 0.8, d["box"]["y1"], es["usbc_cz"] + 2.0)
    br_vol = b.intersect_vol(tray, bridge)
    add_row("H5b", "Dual USB-C pills aligned BACK +Y (0.0mm + bridge)",
            ov_usb < 0.01 and br_vol > 5.0,
            f"ray_ov={ov_usb:.3f}, bridge={br_vol:.1f}mm3")

    ov_am = b.intersect_vol(tray, hw["HW_Amp_MAX98357A"]) + b.intersect_vol(tray, wb["WB_Amp_12mm"]) + b.intersect_vol(cover, wb["WB_Amp_12mm"])
    add_row("H6", "LEFT MAX98357A Amp bay & +12mm upward bend",
            ov_am < 0.01, f"ov+wb={ov_am:.3f}mm3")

    ov_hb = (b.intersect_vol(tray, hw["HW_Power_Hub_GND"]) + b.intersect_vol(tray, hw["HW_Power_Hub_3V3"])
             + b.intersect_vol(tray, wb["WB_Hub_GND_12mm"]) + b.intersect_vol(tray, wb["WB_Hub_3V3_12mm"]))
    gnd_3v3_gap = d["hubs"]["x3v3_0"] - (d["hubs"]["xgnd_0"] + d["hubs"]["wid"])
    dp_centered = abs(d["display"]["cx"]) < 0.01 and abs(d["switch"]["cx"]) < 0.01
    add_row("H7", "Centered Display/Button + GND L / 3V3 R >=60mm sep",
            ov_hb < 0.01 and gnd_3v3_gap >= 60.0 and dp_centered,
            f"ov+wb={ov_hb:.3f}, LR_gap={gnd_3v3_gap:.1f}mm, disp_cx={d['display']['cx']:.1f}")

    stl_1 = os.path.join(STL_DIR, "V0_1_Main_Tray.stl")
    ov45_1, ov60_1, _ = _stl_overhang_stats(stl_1)
    m1 = Mesh.Mesh(stl_1)
    sl_1_flags = _scan_stl_slender_islands(stl_1)
    g1 = _est_grams(stl_1)
    add_row("P1", "V0_1_Main_Tray (1 solid, <=80 ovh>60, 0 slender)",
            len(tray.Solids) == 1 and m1.isSolid() and abs(m1.BoundBox.ZMin) < 0.05 and ov60_1 <= 80.0 and len(sl_1_flags) == 0,
            f"ovh>45={ov45_1:.1f}, ovh>60={ov60_1:.1f}mm2, sln={len(sl_1_flags)}, w={g1:.1f}g")

    stl_2 = os.path.join(STL_DIR, "V0_2_Top_Cover.stl")
    ov45_2, _, _ = _stl_overhang_stats(stl_2)
    m2 = Mesh.Mesh(stl_2)
    cov_drop_ov = max(b.intersect_vol(tray, _tx(cover, dz=dz)) for dz in (3.0, 10.0, 20.0))
    cov_key_trap = b.intersect_vol(key_l, _tx(cover, dz=+1.5)) + b.intersect_vol(key_r, _tx(cover, dz=+1.5))
    key_tray_hold = b.intersect_vol(tray, _tx(key_l, dz=+2.0)) + b.intersect_vol(tray, _tx(key_r, dz=+2.0))
    g2 = _est_grams(stl_2)
    add_row("P2", "V0_2_Top_Cover (drop-in -Z, trapped by L/R keys, 0 ovh)",
            m2.isSolid() and abs(m2.BoundBox.ZMin) < 0.05 and cov_drop_ov < 0.01 and cov_key_trap > 40.0 and key_tray_hold > 25.0 and ov45_2 < 1.0,
            f"drop_ov={cov_drop_ov:.3f}, key_trap={cov_key_trap:.0f}, tray_hold={key_tray_hold:.0f}mm3, ovh={ov45_2:.1f}, w={g2:.1f}g")

    stl_3 = os.path.join(STL_DIR, "V0_3_Rods_Clips_And_Button.stl")
    ov45_3, _, _ = _stl_overhang_stats(stl_3)
    m3 = Mesh.Mesh(stl_3)
    g3 = _est_grams(stl_3)
    add_row("P3", "V0_3_Rods_Clips_And_Button (6 flat rods/keys/cap, 0 ovh)",
            len(rods_comp.Solids) == 6 and m3.isSolid() and abs(m3.BoundBox.ZMin) < 0.05 and ov45_3 < 1.0,
            f"solids={len(rods_comp.Solids)}, ovh>45={ov45_3:.1f}mm2, w={g3:.1f}g")

    tot_g = g1 + g2 + g3
    rate = float(cfg.get("banao3d_rate_inr_per_g", 7.0))
    row1_w = m1.BoundBox.XLength + m2.BoundBox.XLength + 8.0
    row2_w = m3.BoundBox.XLength
    plate_w = max(row1_w, row2_w)
    plate_h = max(m1.BoundBox.YLength, m2.BoundBox.YLength) + m3.BoundBox.YLength + 8.0
    add_row("P4", "3-STL Single Bambu Plate Pack (<=135g, <=240x240)",
            plate_w < 240.0 and plate_h < 240.0 and tot_g <= 135.0,
            f"3/3 solid, {tot_g:.1f}g (Rs.{tot_g * rate:.0f} @ Rs.{rate:.0f}/g), pack=({plate_w:.0f}x{plate_h:.0f}mm)")

    # =========================================================================
    # PART 2: STRICT RODS, CLIPS & BUTTON AUDIT (R1..R6)
    # =========================================================================
    env_all = b.fuse_all([tray, cover] + list(rods.values()))
    for idx_r, rname in enumerate(["Display_Support_Rod", "Mic_Support_Rod", "Speaker_Wire_Seal_Plug",
                                   "Top_Button_Cap", "Lock_Key_Left", "Lock_Key_Right"], start=1):
        rsh = rods[rname]
        ov_static = (b.intersect_vol(tray, rsh) + b.intersect_vol(cover, rsh)
                     + sum(b.intersect_vol(h, rsh) for h in hw.values())
                     + sum(b.intersect_vol(w, rsh) for w in wb.values())
                     + sum(b.intersect_vol(o, rsh) for k, o in rods.items() if k != rname))
        other_env = b.fuse_all([tray, cover] + [o for k, o in rods.items() if k != rname])
        s = {
            "+X": b.intersect_vol(other_env, _tx(rsh, dx=+1.5)),
            "-X": b.intersect_vol(other_env, _tx(rsh, dx=-1.5)),
            "+Y": b.intersect_vol(other_env, _tx(rsh, dy=+1.5)),
            "-Y": b.intersect_vol(other_env, _tx(rsh, dy=-1.5)),
            "+Z": b.intersect_vol(other_env, _tx(rsh, dz=+1.5)),
            "-Z": b.intersect_vol(other_env, _tx(rsh, dz=-1.5)),
        }
        if rname in ("Display_Support_Rod", "Mic_Support_Rod", "Speaker_Wire_Seal_Plug"):
            sw_tr = max(b.intersect_vol(tray, _tx(rsh, dz=dz)) for dz in range(2, 58, 3))
            sw_hw = max(sum(b.intersect_vol(h, _tx(rsh, dz=dz)) for h in hw.values()) for dz in range(2, 58, 3))
            ok_r = ov_static < 0.01 and sw_tr < 0.01 and sw_hw < 0.01 and all(v > 5.0 for v in s.values())
            det = f"ov={ov_static:.2f}, drop(T={sw_tr:.2f},HW={sw_hw:.2f}), min6={min(s.values()):.0f}mm3"
        elif rname in ("Lock_Key_Left", "Lock_Key_Right"):
            sgn = -1.0 if rname == "Lock_Key_Left" else +1.0
            sw_sl = max(b.intersect_vol(tray, _tx(rsh, dx=sgn * d_step)) + b.intersect_vol(cover, _tx(rsh, dx=sgn * d_step))
                        for d_step in (1.5, 4.0, 7.0, 10.0))
            in_key = "-X" if rname == "Lock_Key_Left" else "+X"
            push_key = "+X" if rname == "Lock_Key_Left" else "-X"
            req = [s[push_key], s["+Y"], s["-Y"], s["+Z"], s["-Z"]]
            ok_r = ov_static < 0.01 and sw_sl < 0.01 and s[push_key] > 20.0 and all(v > 5.0 for v in req)
            det = f"ov={ov_static:.2f}, slide={sw_sl:.2f}, in_stop={s[push_key]:.0f}, Y/Z_min={min(s['+Y'],s['-Y'],s['+Z'],s['-Z']):.0f}"
        else:  # Top_Button_Cap
            sw_cv = max(b.intersect_vol(cover, _tx(rsh, dz=-dz)) for dz in (0.5, 2.0, 4.0))
            req = [s["+X"], s["-X"], s["+Y"], s["-Y"], s["+Z"]]
            ok_r = ov_static < 0.01 and sw_cv < 0.01 and s["+Z"] > 80.0 and all(v > 10.0 for v in req)
            det = f"ov={ov_static:.2f}, ins={sw_cv:.2f}, +Z_stop={s['+Z']:.0f}, XY_min={min(s['+X'],s['-X'],s['+Y'],s['-Y']):.0f}"
        add_row(f"R{idx_r}", f"STRICT ROD/CLIP: {rname}", ok_r, det)

    # =========================================================================
    # PART 3: STRICTER HARDWARE VS PARTS AUDIT (D1..D8)
    # =========================================================================
    hw_order = [
        ("HW_Speaker_3740", True),
        ("HW_Display_GMT130", True),
        ("HW_Top_Switch", True),
        ("HW_Mic_INMP441", True),
        ("HW_Power_Hub_GND", False),
        ("HW_Power_Hub_3V3", False),
        ("HW_ESP32_S3", False),
        ("HW_Amp_MAX98357A", False),
    ]
    full_asm = env_all
    for idx_d, (hname, req_all6) in enumerate(hw_order, start=1):
        hsh = hw[hname]
        st_ov = b.intersect_vol(tray, hsh)
        if hname == "HW_Mic_INMP441":
            # Drop behind front recess (+2.0mm +Y), then slide -2.0mm forward (-Y) into pocket
            drop_ov = max(b.intersect_vol(tray, _tx(hsh, dy=+2.0, dz=dz)) for dz in range(2, 58, 3))
            slide_ov = b.intersect_vol(tray, _tx(hsh, dy=+1.0))
            drop_str = f"drop(+2Y)={drop_ov:.2f}, slide(-Y)={slide_ov:.2f}"
            drop_ok = (drop_ov < 0.01 and slide_ov < 0.01)
        else:
            drop_ov = max(b.intersect_vol(tray, _tx(hsh, dz=dz)) for dz in range(2, 60, 2))
            drop_str = f"+Z_drop={drop_ov:.2f}"
            drop_ok = (drop_ov < 0.01)

        ret = {
            "+X": b.intersect_vol(full_asm, _tx(hsh, dx=+1.5)),
            "-X": b.intersect_vol(full_asm, _tx(hsh, dx=-1.5)),
            "+Y": b.intersect_vol(full_asm, _tx(hsh, dy=+1.5)),
            "-Y": b.intersect_vol(full_asm, _tx(hsh, dy=-1.5)),
            "+Z": b.intersect_vol(full_asm, _tx(hsh, dz=+1.5)),
            "-Z": b.intersect_vol(full_asm, _tx(hsh, dz=-1.5)),
        }
        axes_chk = list(ret.values()) if req_all6 else [ret["+X"], ret["-X"], ret["+Y"], ret["-Y"], ret["-Z"]]
        ok_d = (st_ov < 0.01) and drop_ok and all(v > 8.0 for v in axes_chk)
        add_row(f"D{idx_d}", f"STRICT HW-vs-PARTS: {hname}", ok_d,
                f"st={st_ov:.2f}, {drop_str}, min_ret={min(axes_chk):.0f}mm3")

    # =========================================================================
    # PART 4: FULL INTERLOCK AUDIT (TOP COVER + ALL LOCKS)
    # =========================================================================
    lock_env = b.fuse_all([tray, key_l, key_r])
    cov_6 = {ax: b.intersect_vol(lock_env, _tx(cover, **kw)) for ax, kw in [
        ("+X", {"dx": 1.5}), ("-X", {"dx": -1.5}), ("+Y", {"dy": 1.5}), ("-Y", {"dy": -1.5}),
        ("+Z", {"dz": 1.5}), ("-Z", {"dz": -1.5})
    ]}
    add_row("I1", "FULL INTERLOCK: V0_2_Top_Cover locked on ALL 6 axes",
            all(v > 50.0 for v in cov_6.values()),
            f"min6={min(cov_6.values()):.1f}, +Z={cov_6['+Z']:.1f}, -Z={cov_6['-Z']:.1f}mm3")

    App.closeDocument(doc.Name)

    print("\n=== STRICT 4-STAGE BINARY AUDIT (ROBO V0-Rev2 ENCLOSURE: 28 CHECKS) ===")
    fails = 0
    for rid, pair, ok, detail in rows:
        tag = "PASS" if ok else "FAIL"
        if not ok:
            fails += 1
        print(f"  [{tag}] {rid:4s} | {pair:54s} | {detail}")

    if fails > 0:
        raise SystemExit(f"\nSTRICT AUDIT FAILED: {fails}/{len(rows)} rows FAILED!")
    print(f"\nALL 4 AUDITS PASSED ({len(rows)}/{len(rows)} STRICT BINARY PASS, 0 FAILURES)!")


if not globals().get("_V0_AUDIT_DONE"):
    _V0_AUDIT_DONE = True
    run_audit()
