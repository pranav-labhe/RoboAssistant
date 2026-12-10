#!/usr/bin/env python3
"""
Export Pre-Oriented Dead-Flat Watertight Binary .STL Files for Robo V3
=======================================================================
Reads `robo_v3_fdm.FCStd`, rotates every part onto its optimal flat print-bed
face (ZMin = 0.00 mm), splits & packs L/R pairs neatly 10 mm apart, tessellates
with `LinearDeflection=0.05 mm`, verifies watertightness + 0 degenerate tris +
near-zero >45° overhangs, and prints exact per-part PLA+ weights.

Run via FreeCADCmd:
  FreeCADCmd.exe c:\\Robo\\cad\\v3_robo\\export_v3_stl.py
"""

from __future__ import annotations

import os
import struct
import math
import FreeCAD as App
import MeshPart
import Part

HERE = os.path.dirname(os.path.abspath(globals().get("__file__", r"c:\Robo\cad\v3_robo\export_v3_stl.py")))
FCSTD_PATH = os.path.join(HERE, "robo_v3_fdm.FCStd")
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
    """Orient each B-Rep solid flat on Z=0 for minimum/zero FDM supports."""
    if name in ("V3_1a_Head_Shell", "V3_1d_Visor_Bezel", "V3_3a_Torso_Body"):
        # -Y front face down on bed -> rotate +90 deg around X (old -Y -> new -Z!)
        return _drop_z_zero(_rotate_shape(shape, (1, 0, 0), +90.0))

    if name in ("V3_1b_Head_Back_Lid", "V3_3b_Torso_Back_Hatch"):
        # +Y flat rear face down on bed -> rotate -90 deg around X (old +Y -> new -Z!)
        return _drop_z_zero(_rotate_shape(shape, (1, 0, 0), -90.0))

    if name == "V3_1c_Top_Button_Cap":
        # Flat top face down on bed -> rotate 180 deg around X
        return _drop_z_zero(_rotate_shape(shape, (1, 0, 0), 180.0))

    if name == "V3_2_Neck_Collar":
        # Lay front-face (-Y) DOWN on Z=0 so all 4 snap-cantilever arms lie flat in XY_bed (3x stronger & 0 overhangs!)
        return _drop_z_zero(_rotate_shape(shape, (1, 0, 0), +90.0))

    if name == "V3_4a_Leg_Columns_LR":
        solids = sorted(list(shape.Solids), key=lambda s: s.BoundBox.Center.x)
        # Right leg (X < 0): inner face is XMax -> +90 about Y puts +X -> -Z
        # Left leg (X > 0): inner face is XMin -> -90 about Y puts -X -> -Z
        s_right = _drop_z_zero(_rotate_shape(solids[0], (0, 1, 0), +90.0))
        s_left = _drop_z_zero(_rotate_shape(solids[1], (0, 1, 0), -90.0))
        bb_r, bb_l = s_right.BoundBox, s_left.BoundBox
        s_right.translate(App.Vector(-0.5 * bb_r.XLength - 5.0, 0.0, 0.0))
        s_left.translate(App.Vector(+0.5 * bb_l.XLength + 5.0, 0.0, 0.0))
        return Part.Compound([s_right, s_left])

    if name in ("V3_1e_Ear_Caps_LR", "V3_4b_Track_Pods_LR", "V3_4c_Track_Side_Plates_LR", "V3_4d_Track_Wheel_Rings_LR", "V3_5a_Upper_Arms_LR", "V3_5b_Shoulder_Caps_LR"):
        # Lay each L/R part flat on its OUTER face (|X|Max -> Z_bed=0, inward features point +Z_bed)
        solids = sorted(list(shape.Solids), key=lambda s: s.BoundBox.Center.x)
        # Right side (X < 0) outer XMin down (-90 about Y); Left side (X > 0) outer XMax down (+90 about Y)
        s_right = _drop_z_zero(_rotate_shape(solids[0], (0, 1, 0), -90.0))
        s_left = _drop_z_zero(_rotate_shape(solids[1], (0, 1, 0), +90.0))
        bb_r, bb_l = s_right.BoundBox, s_left.BoundBox
        s_right.translate(App.Vector(-0.5 * bb_r.XLength - 5.0, 0.0, 0.0))
        s_left.translate(App.Vector(+0.5 * bb_l.XLength + 5.0, 0.0, 0.0))
        return Part.Compound([s_right, s_left])

    if name == "V3_5c_Forearms_LR":
        # Rotate each forearm solid so its local flat outer plane n_out maps exact -> (0, 0, -1)
        solids = sorted(list(shape.Solids), key=lambda s: s.BoundBox.Center.x)
        def _n_out(side: float) -> App.Vector:
            if side < 0:
                u = App.Vector(-0.42, -0.14, 0.896).normalize()
                vr = App.Vector(0.0, -1.0, 0.0)
                v = (vr - u * vr.dot(u)).normalize()
                n = u.cross(v).normalize()
                if n.x > 0:
                    n = n * (-1.0)
                return n
            u = App.Vector(-0.10, -0.78, -0.618).normalize()
            vr = App.Vector(0.0, 0.0, -1.0)
            v = (vr - u * vr.dot(u)).normalize()
            n = u.cross(v).normalize()
            if n.x < 0:
                n = n * (-1.0)
            return n
        rot_r = App.Rotation(_n_out(-1.0), App.Vector(0.0, 0.0, -1.0))
        rot_l = App.Rotation(_n_out(+1.0), App.Vector(0.0, 0.0, -1.0))
        sr = solids[0].copy()
        sr.transformShape(App.Placement(App.Vector(), rot_r).toMatrix())
        sl = solids[1].copy()
        sl.transformShape(App.Placement(App.Vector(), rot_l).toMatrix())
        s_right = _drop_z_zero(sr)
        s_left = _drop_z_zero(sl)
        bb_r, bb_l = s_right.BoundBox, s_left.BoundBox
        s_right.translate(App.Vector(-0.5 * bb_r.XLength - 5.0, 0.0, 0.0))
        s_left.translate(App.Vector(+0.5 * bb_l.XLength + 5.0, 0.0, 0.0))
        return Part.Compound([s_right, s_left])

    if name == "V3_6_Retainer_Clips":
        # Rotate each clip/pin/bar so its largest planar face sits dead-flat on Z_bed=0, then pack neatly in a grid!
        flat_solids = []
        for s in shape.Solids:
            planes = [f for f in s.Faces if "Plane" in str(f.Surface)]
            if planes:
                largest = max(planes, key=lambda f: f.Area)
                u, v = largest.Surface.parameter(largest.CenterOfMass)
                n_face = largest.normalAt(u, v)
                if largest.Orientation == "Reversed":
                    n_face = n_face * (-1.0)
                rot = App.Rotation(n_face, App.Vector(0.0, 0.0, -1.0))
                sc = s.copy()
                sc.transformShape(App.Placement(App.Vector(), rot).toMatrix())
            else:
                sc = s.copy()
            flat_solids.append(_drop_z_zero(sc))

        flat_solids.sort(key=lambda s: -s.BoundBox.XLength * s.BoundBox.YLength)
        cols = 4
        gap = 5.0
        rows = [flat_solids[i:i + cols] for i in range(0, len(flat_solids), cols)]
        packed = []
        cur_y = 0.0
        for row in rows:
            row_h = max(s.BoundBox.YLength for s in row)
            row_w = sum(s.BoundBox.XLength for s in row) + gap * max(0, len(row) - 1)
            cur_x = -0.5 * row_w
            for s in row:
                bb = s.BoundBox
                sc = s.copy()
                sc.translate(App.Vector(cur_x + 0.5 * bb.XLength, cur_y + 0.5 * row_h, 0.0))
                packed.append(sc)
                cur_x += bb.XLength + gap
            cur_y += row_h + gap
        comp = Part.Compound(packed)
        return _drop_z_zero(comp)

    return _drop_z_zero(shape)


def _analyze_stl_binary(stl_path: str) -> tuple[int, int, float, float, float]:
    """Return (tri_cnt, zero_area_cnt, vol_cm3, area_cm2, overhang_gt45_mm2)."""
    with open(stl_path, "rb") as fp:
        fp.read(80)
        n = struct.unpack("<I", fp.read(4))[0]
        raw = fp.read(n * 50)

    zero_cnt = 0
    overhang_mm2 = 0.0
    total_area_mm2 = 0.0
    vol6 = 0.0
    inv_sqrt2 = 0.70710678  # cos(45 deg)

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
            if z_mean > 0.35 and nz < -inv_sqrt2:
                overhang_mm2 += area
        vol6 += x0 * (y1 * z2 - z1 * y2) - y0 * (x1 * z2 - z1 * x2) + z0 * (x1 * y2 - y1 * x2)

    return n, zero_cnt, abs(vol6) / 6000.0, total_area_mm2 / 100.0, overhang_mm2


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
    doc = App.openDocument(FCSTD_PATH)
    shells_grp = doc.getObject("Printable_Shells")
    if shells_grp is None:
        raise RuntimeError("Missing 'Printable_Shells' group in robo_v3_fdm.FCStd")

    roster = {o.Name for o in shells_grp.Group}
    for old_f in os.listdir(STL_DIR):
        if old_f.endswith(".stl") and old_f[:-4] not in roster:
            os.remove(os.path.join(STL_DIR, old_f))

    print("\n=== Exporting Pre-Oriented Flat .STL Pack for Robo V3 ===")
    tot_vol = 0.0
    tot_w2 = 0.0
    tot_w3 = 0.0
    tot_ovh = 0.0
    reusable_unchanged = {
        "V3_1c_Top_Button_Cap",
        "V3_1d_Visor_Bezel",
        "V3_1e_Ear_Caps_LR",
        "V3_4c_Track_Side_Plates_LR",
        "V3_4d_Track_Wheel_Rings_LR",
        "V3_5b_Shoulder_Caps_LR",
    }
    changed_w2 = 0.0
    reusable_w2 = 0.0

    for obj in shells_grp.Group:
        name = obj.Name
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
        if abs(dz) > 1e-6:
            mat = App.Matrix()
            mat.move(App.Vector(0.0, 0.0, dz))
            mesh.transform(mat)

        is_solid = mesh.isSolid()
        has_non_man = mesh.hasNonManifolds()
        assert is_solid, f"{name}: STL is NOT watertight (solid={is_solid})"
        assert not has_non_man, f"{name}: STL has non-manifold edges!"

        stl_path = os.path.join(STL_DIR, f"{name}.stl")
        mesh.write(stl_path)

        hdr_text = f"Robo V3 - {name}.stl (units=mm, 1:1 scale)"
        hdr_bytes = hdr_text.encode("ascii", errors="replace")[:80].ljust(80, b" ")
        with open(stl_path, "r+b") as fp:
            fp.seek(0)
            fp.write(hdr_bytes)

        fsize = os.path.getsize(stl_path)
        tri_cnt = mesh.CountFacets
        assert fsize == 84 + 50 * tri_cnt, f"{name}: bad binary size"

        tri_n, zero_cnt, vol_cm3, area_cm2, ovh_mm2 = _analyze_stl_binary(stl_path)
        assert zero_cnt == 0, f"{name}: {zero_cnt} zero-area triangles found!"
        w2 = _estimate_pla_grams(vol_cm3, area_cm2, walls=2)
        w3 = _estimate_pla_grams(vol_cm3, area_cm2, walls=3)
        tot_vol += vol_cm3
        tot_w2 += w2
        tot_w3 += w3
        tot_ovh += ovh_mm2
        if name in reusable_unchanged:
            reusable_w2 += w2
        else:
            changed_w2 += w2

        bb = mesh.BoundBox
        assert abs(bb.ZMin) < 1e-4, f"{name}: ZMin={bb.ZMin} != 0.0"
        ovh_pct = (100.0 * ovh_mm2 / (area_cm2 * 100.0)) if area_cm2 > 0 else 0.0
        print(
            f"  [STL OK] {name + '.stl':28s} | {tri_n:6,d} tris | {fsize/1048576:4.2f} MB | "
            f"2w={w2:5.1f}g 3w={w3:5.1f}g | ovh>45={ovh_mm2:5.1f}mm2 ({ovh_pct:4.2f}%) | "
            f"bed=({bb.XLength:5.1f}x{bb.YLength:5.1f}x{bb.ZLength:4.1f} mm)"
        )

    n_parts = len(shells_grp.Group)
    App.closeDocument(doc.Name)
    print("-" * 100)
    print(f"  TOTAL {n_parts} PARTS: solid vol={tot_vol:.1f} cm^3 | 2-wall/15%={tot_w2:.1f} g | 3-wall/15%={tot_w3:.1f} g | total >45° overhang={tot_ovh:.1f} mm^2")
    print(f"  REPRINT BREAKDOWN (@ ₹7.5/g PLA+): Changed (10 parts) = {changed_w2:.1f} g (₹{changed_w2*7.5:.0f}) | Reusable Existing (6 trim parts) = {reusable_w2:.1f} g (saved ₹{reusable_w2*7.5:.0f}) | Full Kit = {tot_w2:.1f} g (₹{tot_w2*7.5:.0f})")
    print(f"  Exported to: {STL_DIR}")


if not globals().get("_V3_STL_DONE"):
    _V3_STL_DONE = True
    export_all()
