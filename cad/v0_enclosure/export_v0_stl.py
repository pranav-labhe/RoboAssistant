#!/usr/bin/env python3
"""
Export Pre-Oriented Dead-Flat Watertight Binary .STL Files for Robo V0-Rev2
===========================================================================
Orients V0_1_Main_Tray, V0_2_Top_Cover, and all 6 pieces of
V0_3_Rods_Clips_And_Button dead-flat on Z=0 with zero/minimal overhangs.
"""

from __future__ import annotations

import json
import math
import os
import struct
import FreeCAD as App
import MeshPart
import Part

HERE = os.path.dirname(os.path.abspath(globals().get("__file__", r"c:\Robo\cad\v0_enclosure\export_v0_stl.py")))
FCSTD_PATH = os.path.join(HERE, "robo_v0_enclosure.FCStd")
CFG_PATH = os.path.join(HERE, "measurements.json")
STL_DIR = os.path.join(HERE, "stl")


def _rotate_shape(sh: Part.Shape, axis: tuple[float, float, float], deg: float) -> Part.Shape:
    cp = sh.copy()
    cp.rotate(App.Vector(0.0, 0.0, 0.0), App.Vector(*axis), float(deg))
    return cp


def _drop_z_zero(sh: Part.Shape) -> Part.Shape:
    cp = sh.copy()
    pts = cp.tessellate(0.08)[0]
    if pts:
        xs = [p.x for p in pts]
        ys = [p.y for p in pts]
        zs = [p.z for p in pts]
        cp.translate(App.Vector(-0.5 * (min(xs) + max(xs)), -0.5 * (min(ys) + max(ys)), -float(min(zs))))
    else:
        bb = cp.BoundBox
        cp.translate(App.Vector(-0.5 * (bb.XMin + bb.XMax), -0.5 * (bb.YMin + bb.YMax), -float(bb.ZMin)))
    return cp


def orient_for_flat_bed(name: str, shape: Part.Shape) -> Part.Shape:
    if name == "V0_1_Main_Tray":
        return _drop_z_zero(shape)

    if name == "V0_2_Top_Cover":
        # Flat slab with central button bore -> 0 overhang either way; flip flat on Z=0
        return _drop_z_zero(shape)

    if name == "V0_3_Rods_Clips_And_Button":
        # 6 solids identified deterministically by (cx, cy, cz):
        #   Display_Support_Rod     : cy ~ -41, cx ~ -11
        #   Mic_Support_Rod         : cy ~ -45, cx ~ +14.5
        #   Speaker_Wire_Seal_Plug  : cy ~ +10, cx ~ -3
        #   Top_Button_Cap          : cy ~ -1.5, cx ~ -2, cz ~ 58
        #   Lock_Key_Left           : cy ~ 0, cx < -40, cz > 60
        #   Lock_Key_Right          : cy ~ 0, cx > +40, cz > 60
        flat_solids = []
        for s in shape.Solids:
            bb = s.BoundBox
            cx, cy, cz = bb.Center.x, bb.Center.y, bb.Center.z
            if cy < -35.0:
                # Display_Support_Rod & Mic_Support_Rod: both have flat +Y back face -> -90 deg about X puts +Y -> -Z_bed!
                flat_solids.append(_drop_z_zero(_rotate_shape(s, (1, 0, 0), -90.0)))
            elif cy > 5.0:
                # Speaker_Wire_Seal_Plug: flat -Y flange back -> +90 deg about X puts -Y -> -Z_bed!
                flat_solids.append(_drop_z_zero(_rotate_shape(s, (1, 0, 0), +90.0)))
            elif cz > 60.0 and abs(cx) > 40.0:
                # Lock_Key_Left & Lock_Key_Right: flat bottom + upright 42-deg gable peak -> 0 overhang!
                flat_solids.append(_drop_z_zero(s))
            else:
                # Top_Button_Cap: wider Ø18 flange on Z=0, Ø13.4 stem pointing UP -> 0 overhang!
                flat_solids.append(_drop_z_zero(s))

        flat_solids.sort(key=lambda s: -s.BoundBox.XLength * s.BoundBox.YLength)
        packed = []
        cur_x = 0.0
        gap = 6.0
        for s in flat_solids:
            bb = s.BoundBox
            sc = s.copy()
            sc.translate(App.Vector(cur_x + 0.5 * bb.XLength, 0.0, 0.0))
            packed.append(sc)
            cur_x += bb.XLength + gap
        return _drop_z_zero(Part.Compound(packed))

    return _drop_z_zero(shape)


def _analyze_stl_binary(stl_path: str) -> tuple[int, int, float, float, float, float]:
    with open(stl_path, "rb") as fp:
        fp.read(80)
        n = struct.unpack("<I", fp.read(4))[0]
        raw = fp.read(n * 50)

    zero_cnt = 0
    ovh45 = 0.0
    ovh60 = 0.0
    total_area_mm2 = 0.0
    vol6 = 0.0
    cos45 = 0.70710678  # |nz| > sin(45) -> >45 deg from vertical
    cos60 = 0.86602540  # |nz| > sin(60) -> >60 deg severe overhang from vertical

    for i in range(n):
        off = i * 50
        _, _, _, x0, y0, z0, x1, y1, z1, x2, y2, z2 = struct.unpack_from("<12f", raw, off)
        ux, uy, uz = x1 - x0, y1 - y0, z1 - z0
        vx, vy, vz = x2 - x0, y2 - y0, z2 - z0
        cx = uy * vz - uz * vy
        cy = uz * vx - ux * vz
        cz = ux * vy - uy * vx
        mag = math.sqrt(cx * cx + cy * cy + cz * cz)
        area = 0.5 * mag
        if area < 1e-10:
            zero_cnt += 1
        else:
            total_area_mm2 += area
            nz = cz / mag
            z_mean = (z0 + z1 + z2) / 3.0
            if z_mean > 0.35:
                if nz < -cos45:
                    ovh45 += area
                if nz < -cos60:
                    ovh60 += area
        vol6 += x0 * (y1 * z2 - z1 * y2) - y0 * (x1 * z2 - z1 * x2) + z0 * (x1 * y2 - y1 * x2)

    return n, zero_cnt, abs(vol6) / 6000.0, total_area_mm2 / 100.0, ovh45, ovh60


def _estimate_pla_grams(vol_cm3: float, area_cm2: float, walls: int = 2, infill: float = 0.15) -> float:
    rho = 1.24
    wall_cm = walls * 0.04
    t_eff_cm = (2.0 * vol_cm3 / area_cm2) if area_cm2 > 0 else 0.0
    if t_eff_cm <= 2.0 * wall_cm:
        eff_vol = vol_cm3 * 0.96
    else:
        shell_vol = min(vol_cm3, area_cm2 * wall_cm * 0.92)
        core_vol = max(0.0, vol_cm3 - shell_vol)
        eff_vol = shell_vol + core_vol * infill
    return eff_vol * rho


def export_all() -> None:
    os.makedirs(STL_DIR, exist_ok=True)
    with open(CFG_PATH, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    rate = float(cfg.get("banao3d_rate_inr_per_g", 7.0))

    doc = App.openDocument(FCSTD_PATH)
    part_names = ["V0_1_Main_Tray", "V0_2_Top_Cover", "V0_3_Rods_Clips_And_Button"]

    roster = set(part_names)
    for old_f in os.listdir(STL_DIR):
        if old_f.endswith(".stl") and old_f[:-4] not in roster:
            os.remove(os.path.join(STL_DIR, old_f))

    print("\n=== Exporting Pre-Oriented Flat .STL Pack for Robo V0-Rev2 Enclosure ===")
    tot_vol = 0.0
    tot_w2 = 0.0
    tot_ovh45 = 0.0
    tot_ovh60 = 0.0

    for name in part_names:
        obj = doc.getObject(name)
        if obj is None:
            raise RuntimeError(f"Missing object {name} in {FCSTD_PATH}")
        shape = obj.Shape
        assert shape.isValid() and shape.Volume > 0, f"Invalid B-Rep shape: {name}"

        flat_shape = orient_for_flat_bed(name, shape)
        mesh = MeshPart.meshFromShape(
            Shape=flat_shape,
            LinearDeflection=0.05,
            AngularDeflection=0.15,
            Relative=False,
        )
        dz = -float(mesh.BoundBox.ZMin)
        if abs(dz) > 1e-4:
            mesh.translate(0.0, 0.0, dz)

        stl_path = os.path.join(STL_DIR, f"{name}.stl")
        mesh.write(stl_path)

        tris, zeros, vol_cm3, area_cm2, ovh45, ovh60 = _analyze_stl_binary(stl_path)
        if not mesh.isSolid() or zeros > 0:
            raise RuntimeError(f"STL defect in {name}: isSolid={mesh.isSolid()} zeros={zeros}")

        w2 = _estimate_pla_grams(vol_cm3, area_cm2, walls=2, infill=0.15)
        tot_vol += vol_cm3
        tot_w2 += w2
        tot_ovh45 += ovh45
        tot_ovh60 += ovh60

        bb = mesh.BoundBox
        print(
            f"  [STL OK] {name:27s} | {tris:5d} tris | 2w={w2:5.1f}g (Rs.{w2 * rate:5.0f})"
            f" | ovh>45={ovh45:5.1f}mm2 | ovh>60={ovh60:5.1f}mm2"
            f" | bed=({bb.XLength:5.1f}x{bb.YLength:5.1f}x{bb.ZLength:4.1f} mm) | ZMin={bb.ZMin:.2f}"
        )

    print(
        f"  TOTAL 3 PARTS: vol={tot_vol:.1f} cm3 | 2-wall/15% PLA+={tot_w2:.1f} g"
        f" | Banao3D (@ Rs.{rate:.0f}/g) = Rs.{tot_w2 * rate:.0f}"
        f" | tot ovh>45={tot_ovh45:.1f} mm2 | tot ovh>60={tot_ovh60:.1f} mm2"
    )
    App.closeDocument(doc.Name)


if not globals().get("_V0_EXPORT_DONE"):
    _V0_EXPORT_DONE = True
    export_all()
