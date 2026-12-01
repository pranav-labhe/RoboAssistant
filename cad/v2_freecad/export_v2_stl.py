#!/usr/bin/env python3
"""
Export Crisp Watertight Binary .STL Files from `toy_v2_clamshell.FCStd`
========================================================================
Tessellates all 10 parts in `Printable_Shells` using FreeCAD `MeshPart.meshFromShape`
(`LinearDeflection=0.05 mm`, `AngularDeflection=0.15 rad`), drops each part cleanly to
`Z_min = 0.00 mm`, sanitizes the 80-byte binary header, and verifies watertightness.

Run via FreeCADCmd:
  FreeCADCmd.exe c:\\Robo\\cad\\v2_freecad\\export_v2_stl.py
"""

from __future__ import annotations

import os
import struct
import FreeCAD as App
import MeshPart

HERE = os.path.dirname(os.path.abspath(globals().get("__file__", r"c:\Robo\cad\v2_freecad\export_v2_stl.py")))
FCSTD_PATH = os.path.join(HERE, "toy_v2_clamshell.FCStd")
STL_DIR = os.path.join(HERE, "stl")


def export_all() -> None:
    os.makedirs(STL_DIR, exist_ok=True)
    doc = App.openDocument(FCSTD_PATH)
    shells_grp = doc.getObject("Printable_Shells")
    if shells_grp is None:
        raise RuntimeError("Missing 'Printable_Shells' group in toy_v2_clamshell.FCStd")

    print("\n--- Exporting V2 B-Rep Solids to Watertight Binary .STL ---")
    for obj in shells_grp.Group:
        name = obj.Name
        shape = obj.Shape
        assert shape.isValid() and shape.Volume > 0, f"Invalid B-Rep shape: {name}"

        mesh = MeshPart.meshFromShape(
            Shape=shape,
            LinearDeflection=0.05,
            AngularDeflection=0.15,
            Relative=False,
        )
        # Drop Z_min cleanly to 0.00 mm on the print bed
        dz = -float(mesh.BoundBox.ZMin)
        mat = App.Matrix()
        mat.move(App.Vector(0.0, 0.0, dz))
        mesh.transform(mat)

        is_solid = mesh.isSolid()
        has_non_man = mesh.hasNonManifolds()
        assert is_solid, f"{name}: exported mesh is NOT solid (watertight check failed)!"
        assert not has_non_man, f"{name}: exported mesh has non-manifold edges!"

        stl_path = os.path.join(STL_DIR, f"{name}.stl")
        mesh.write(stl_path)

        # Sanitize 80-byte binary STL header cleanly (leaving triangle payload untouched)
        hdr_text = f"Toy V2 - {name}.stl (units=mm, 1:1 scale)"
        hdr_bytes = hdr_text.encode("ascii", errors="replace")[:80].ljust(80, b" ")
        with open(stl_path, "r+b") as fp:
            fp.seek(0)
            fp.write(hdr_bytes)

        fsize = os.path.getsize(stl_path)
        tri_cnt = mesh.CountFacets
        assert fsize == 84 + 50 * tri_cnt, f"{name}: unexpected STL size {fsize} vs {84 + 50 * tri_cnt}"

        bb = mesh.BoundBox
        assert abs(bb.ZMin) < 1e-4, f"{name}: ZMin={bb.ZMin} != 0.0"
        print(
            f"  [STL OK] {name + '.stl':28s} | {tri_cnt:7,d} tris | {fsize / 1048576:5.2f} MB | "
            f"solid={is_solid} nonman={has_non_man} | ZMin={bb.ZMin:.2f} | "
            f"size=({bb.XLength:5.1f} x {bb.YLength:5.1f} x {bb.ZLength:5.1f} mm)"
        )

    n_exported = len(shells_grp.Group)
    App.closeDocument(doc.Name)
    print(f"\nAll {n_exported} V2 .STL files exported and verified -> {STL_DIR}")


if not globals().get("_V2_STL_EXPORT_RAN"):
    _V2_STL_EXPORT_RAN = True
    export_all()
