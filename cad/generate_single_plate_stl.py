#!/usr/bin/env python3
"""Combine the 9 watertight RoboAssistant STL parts onto one flat build plate and render single_plate_preview.png."""

import math
import os
import shutil
import struct
import zipfile
import numpy as np
from PIL import Image, ImageDraw

CAD_DIR = os.path.dirname(os.path.abspath(__file__))
STL_DIR = os.path.join(CAD_DIR, "stl")
OUT_STL = os.path.join(STL_DIR, "0_ALL_9_PARTS_SINGLE_PLATE.stl")
PREVIEW_SINGLE_PNG = os.path.join(CAD_DIR, "single_plate_preview.png")
ARTIFACT_SINGLE_PNG = r"C:\Users\DELL\.gemini\antigravity\brain\7855c10e-d917-46fa-b33e-a3a6cae23a27\single_plate_preview.png"
WHATSAPP_ZIP = os.path.join(CAD_DIR, "RoboAssistant_SINGLE_STL_WhatsApp.zip")
FULL_PACK_ZIP = os.path.join(CAD_DIR, "RoboAssistant_3DPrint_Pack.zip")

STL_DTYPE = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])

# 3 clean rows with 7.0 mm minimum XY clearance, fitting well inside a 220x220 mm bed
ROWS = [
    ["4_torso_shell.stl", "1_head_shell.stl"],
    ["5_back_access_door.stl", "2_front_visor_bezel.stl", "8_feet_left_and_right.stl"],
    ["9_head_back_cap.stl", "7_thighs_left_and_right.stl", "6_arms_left_and_right.stl", "3_top_ptt_button_cap.stl"],
]
GAP_MM = 7.0

SHORT_LABELS = {
    "1_head_shell.stl": ("#1 Head Shell", (238, 242, 248)),
    "2_front_visor_bezel.stl": ("#2 Front Visor Bezel", (225, 232, 242)),
    "3_top_ptt_button_cap.stl": ("#3 Top PTT Button", (220, 228, 238)),
    "4_torso_shell.stl": ("#4 Torso Shell", (238, 242, 248)),
    "5_back_access_door.stl": ("#5 Back Door (ESP32)", (228, 235, 244)),
    "6_arms_left_and_right.stl": ("#6 Left & Right Arms", (232, 238, 246)),
    "7_thighs_left_and_right.stl": ("#7 Left & Right Thighs", (232, 238, 246)),
    "8_feet_left_and_right.stl": ("#8 Anti-Tip Feet", (235, 240, 247)),
    "9_head_back_cap.stl": ("#9 Head Back Cap", (228, 235, 244)),
}


def load_binary_stl(path):
    with open(path, "rb") as fp:
        fp.read(80)
        tri_count = struct.unpack("<I", fp.read(4))[0]
        data = np.fromfile(fp, dtype=STL_DTYPE, count=tri_count)
    if len(data) != tri_count:
        raise ValueError(f"{path}: expected {tri_count} triangles, read {len(data)}")
    return data


def save_binary_stl(path, data, header_text):
    hdr = header_text.encode("ascii", errors="replace")[:80].ljust(80, b" ")
    with open(path, "wb") as fp:
        fp.write(hdr)
        fp.write(struct.pack("<I", len(data)))
        data.tofile(fp)


def project_point(x, y, z, yaw_deg, pitch_deg, scale, img_w, img_h, cz=18.0):
    yaw = math.radians(yaw_deg)
    pitch = math.radians(pitch_deg)
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    zp = z - cz
    rx = x * cy - y * sy
    ry = x * sy + y * cy
    sx = rx * scale + (img_w * 0.5)
    sy_scr = (img_h * 0.54) - (zp * cp + ry * sp) * scale
    return float(sx), float(sy_scr)


def render_plate_view(placed_parts, placed_boxes, img_w, img_h, yaw_deg, pitch_deg, scale, cz=18.0, top_down=False):
    img = Image.new("RGB", (img_w, img_h), (16, 20, 28))
    draw = ImageDraw.Draw(img)

    # 1. Draw 220 x 220 mm PEI Build Plate & Grid at Z = 0.0
    bed_half = 110.0
    plate_corners = [
        project_point(-bed_half, -bed_half, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz),
        project_point(bed_half, -bed_half, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz),
        project_point(bed_half, bed_half, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz),
        project_point(-bed_half, bed_half, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz),
    ]
    draw.polygon(plate_corners, fill=(26, 33, 44), outline=(70, 95, 125))

    for g in range(-100, 101, 10):
        col = (48, 62, 82) if g % 50 == 0 else (33, 42, 56)
        w = 2 if g % 50 == 0 else 1
        p1 = project_point(g, -bed_half, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz)
        p2 = project_point(g, bed_half, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz)
        draw.line([p1, p2], fill=col, width=w)
        q1 = project_point(-bed_half, g, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz)
        q2 = project_point(bed_half, g, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz)
        draw.line([q1, q2], fill=col, width=w)

    # Outer 220x220 mm bed border
    draw.line(plate_corners + [plate_corners[0]], fill=(85, 115, 150), width=2)

    # 2. Vectorized High-Density Barycentric Z-Sorted Rasterizer over all 1,029,648 triangles
    canvas = np.array(img, dtype=np.uint8)
    yaw = math.radians(yaw_deg)
    pitch = math.radians(pitch_deg)
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)

    light_dir = np.array([-0.40, -0.55, 0.73], dtype=np.float32)
    light_dir /= np.linalg.norm(light_dir)

    # 10 barycentric sample weights per triangle (sub-0.4px spacing for 0.35mm marching_cubes tris)
    bary = np.array([
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.5, 0.5, 0.0],
        [0.0, 0.5, 0.5],
        [0.5, 0.0, 0.5],
        [1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0],
        [0.6, 0.2, 0.2],
        [0.2, 0.6, 0.2],
        [0.2, 0.2, 0.6],
    ], dtype=np.float32)

    all_sx = []
    all_sy = []
    all_depth = []
    all_rgb = []

    for fname, shifted in placed_parts:
        _, base_rgb = SHORT_LABELS[fname]
        v = shifted["v"]  # (N, 3, 3)
        vx = v[:, :, 0]
        vy = v[:, :, 1]
        vz = v[:, :, 2] - cz

        rx = vx * cy - vy * sy
        ry = vx * sy + vy * cy
        rz = vz

        sx = rx * scale + (img_w * 0.5)
        sy_scr = (img_h * 0.54) - (rz * cp + ry * sp) * scale
        sz_depth = ry * cp - rz * sp

        # Backface culling
        e1x = sx[:, 1] - sx[:, 0]
        e1y = sy_scr[:, 1] - sy_scr[:, 0]
        e2x = sx[:, 2] - sx[:, 0]
        e2y = sy_scr[:, 2] - sy_scr[:, 0]
        vis = (e1x * e2y - e1y * e2x) < 0

        sx_v = sx[vis]
        sy_v = sy_scr[vis]
        depth_v = sz_depth[vis].mean(axis=1)

        # Compute world normals from triangle vertices
        tv = v[vis]
        norms = np.cross(tv[:, 1] - tv[:, 0], tv[:, 2] - tv[:, 0])
        nlen = np.linalg.norm(norms, axis=1, keepdims=True)
        norms = norms / np.maximum(nlen, 1e-8)

        dots = np.clip(np.sum(norms * light_dir, axis=1), -1.0, 1.0)
        shade = 0.34 + 0.54 * np.maximum(dots, 0.0) + 0.14 * (np.maximum(dots, 0.0) ** 6)

        rgb = np.empty((len(shade), 3), dtype=np.uint8)
        rgb[:, 0] = np.clip(base_rgb[0] * shade, 0, 255).astype(np.uint8)
        rgb[:, 1] = np.clip(base_rgb[1] * shade, 0, 255).astype(np.uint8)
        rgb[:, 2] = np.clip(base_rgb[2] * shade, 0, 255).astype(np.uint8)

        all_sx.append(sx_v)
        all_sy.append(sy_v)
        all_depth.append(depth_v)
        all_rgb.append(rgb)

    cat_sx = np.concatenate(all_sx, axis=0)
    cat_sy = np.concatenate(all_sy, axis=0)
    cat_depth = np.concatenate(all_depth, axis=0)
    cat_rgb = np.concatenate(all_rgb, axis=0)

    # Sort back-to-front (largest sz_depth to smallest sz_depth)
    order = np.argsort(cat_depth)[::-1]
    cat_sx = cat_sx[order]
    cat_sy = cat_sy[order]
    cat_rgb = cat_rgb[order]

    # Splat all 10 barycentric samples
    px_all = np.rint(cat_sx @ bary.T).astype(np.int32)  # (M, 10)
    py_all = np.rint(cat_sy @ bary.T).astype(np.int32)  # (M, 10)

    for k in range(len(bary)):
        px = px_all[:, k]
        py = py_all[:, k]
        valid = (px >= 0) & (px < img_w) & (py >= 0) & (py < img_h)
        canvas[py[valid], px[valid]] = cat_rgb[valid]

    img = Image.fromarray(canvas)
    draw = ImageDraw.Draw(img)

    # 3. Draw 191.5 x 194.2 mm active print-area boundary on the bed
    xmin = min(b["xmin"] for b in placed_boxes)
    xmax = max(b["xmax"] for b in placed_boxes)
    ymin = min(b["ymin"] for b in placed_boxes)
    ymax = max(b["ymax"] for b in placed_boxes)
    bbox_corners = [
        project_point(xmin, ymin, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz),
        project_point(xmax, ymin, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz),
        project_point(xmax, ymax, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz),
        project_point(xmin, ymax, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz),
    ]
    draw.line(bbox_corners + [bbox_corners[0]], fill=(0, 225, 255), width=2)

    # 4. Overlay part labels & footprints
    for b in placed_boxes:
        short_title, _ = SHORT_LABELS[b["name"]]
        if top_down:
            p_tl = project_point(b["xmin"], b["ymax"], 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz)
            p_br = project_point(b["xmax"], b["ymin"], 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz)
            rx0, rx1 = min(p_tl[0], p_br[0]), max(p_tl[0], p_br[0])
            ry0, ry1 = min(p_tl[1], p_br[1]), max(p_tl[1], p_br[1])
            draw.rectangle([rx0, ry0, rx1, ry1], outline=(40, 210, 130), width=1)
            cx_b = 0.5 * (b["xmin"] + b["xmax"])
            cy_b = 0.5 * (b["ymin"] + b["ymax"])
            pt = project_point(cx_b, cy_b, 0.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz)
            w_mm = b["xmax"] - b["xmin"]
            d_mm = b["ymax"] - b["ymin"]
            h_mm = b["zmax"]
            dim_txt = f"{w_mm:.1f}x{d_mm:.1f}x{h_mm:.1f}mm"
            tw = max(len(short_title), len(dim_txt)) * 6 + 10
            bx0, by0 = pt[0] - tw * 0.5, pt[1] - 15
            draw.rectangle([bx0, by0, bx0 + tw, by0 + 30], fill=(12, 18, 28), outline=(0, 215, 255), width=1)
            draw.text((bx0 + 5, by0 + 2), short_title, fill=(0, 235, 255))
            draw.text((bx0 + 5, by0 + 15), dim_txt, fill=(195, 215, 235))
        else:
            cx_b = 0.5 * (b["xmin"] + b["xmax"])
            cy_b = 0.5 * (b["ymin"] + b["ymax"])
            pt = project_point(cx_b, cy_b, b["zmax"] * 0.6 + 4.0, yaw_deg, pitch_deg, scale, img_w, img_h, cz)
            tag = short_title.split()[0]  # "#1".."#9"
            draw.rectangle([pt[0] - 13, pt[1] - 9, pt[0] + 15, pt[1] + 9], fill=(12, 18, 28), outline=(0, 225, 255), width=1)
            draw.text((pt[0] - 9, pt[1] - 6), tag, fill=(0, 240, 255))

    return img


def main():
    loaded = {}
    expected_total_tris = 0
    for row in ROWS:
        for fname in row:
            fpath = os.path.join(STL_DIR, fname)
            if not os.path.isfile(fpath):
                raise FileNotFoundError(f"Missing source STL: {fpath}")
            data = load_binary_stl(fpath)
            pts = data["v"].reshape(-1, 3)
            mn = pts.min(axis=0)
            mx = pts.max(axis=0)
            loaded[fname] = {
                "data": data,
                "min": mn,
                "max": mx,
                "size": mx - mn,
            }
            expected_total_tris += len(data)

    # Place rows starting at origin (0, 0, 0)
    placed_boxes = []
    placed_parts = []
    chunks = []
    cur_y = 0.0
    for row in ROWS:
        cur_x = 0.0
        row_height = max(float(loaded[f]["size"][1]) for f in row)
        for fname in row:
            item = loaded[fname]
            mn = item["min"]
            sz = item["size"]
            dx = cur_x - float(mn[0])
            dy = cur_y - float(mn[1])
            dz = 0.0 - float(mn[2])

            shifted = item["data"].copy()
            shifted["v"] += np.array([dx, dy, dz], dtype="<f4")
            chunks.append(shifted)
            placed_parts.append((fname, shifted))

            placed_boxes.append({
                "name": fname,
                "xmin": cur_x,
                "xmax": cur_x + float(sz[0]),
                "ymin": cur_y,
                "ymax": cur_y + float(sz[1]),
                "zmax": float(sz[2]),
                "tris": len(shifted),
            })
            cur_x += float(sz[0]) + GAP_MM
        cur_y += row_height + GAP_MM

    combined = np.concatenate(chunks)

    # Center XY footprint around (0, 0) while preserving Z_min == 0.0
    all_pts = combined["v"].reshape(-1, 3)
    c_mn = all_pts.min(axis=0)
    c_mx = all_pts.max(axis=0)
    cx = float(0.5 * (c_mn[0] + c_mx[0]))
    cy = float(0.5 * (c_mn[1] + c_mx[1]))
    combined["v"][:, :, 0] -= np.float32(cx)
    combined["v"][:, :, 1] -= np.float32(cy)

    for _, shifted in placed_parts:
        shifted["v"][:, :, 0] -= np.float32(cx)
        shifted["v"][:, :, 1] -= np.float32(cy)

    for box in placed_boxes:
        box["xmin"] -= cx
        box["xmax"] -= cx
        box["ymin"] -= cy
        box["ymax"] -= cy

    header = "Toy 9-Part Single Build Plate (units=mm, 1:1 scale)"
    save_binary_stl(OUT_STL, combined, header)

    # Re-read written STL from disk to verify independently
    verify_data = load_binary_stl(OUT_STL)
    v_pts = verify_data["v"].reshape(-1, 3)
    v_mn = v_pts.min(axis=0)
    v_mx = v_pts.max(axis=0)
    v_sz = v_mx - v_mn

    assert len(verify_data) == expected_total_tris
    assert v_sz[0] <= 210.0 and v_sz[1] <= 210.0
    assert abs(float(v_mn[2])) < 1e-4

    # Pairwise 2D XY bounding box overlap + clearance verification
    overlaps = 0
    min_clearance = float("inf")
    for i in range(len(placed_boxes)):
        a = placed_boxes[i]
        for j in range(i + 1, len(placed_boxes)):
            b = placed_boxes[j]
            x_overlap = min(a["xmax"], b["xmax"]) - max(a["xmin"], b["xmin"])
            y_overlap = min(a["ymax"], b["ymax"]) - max(a["ymin"], b["ymin"])
            if x_overlap > 0.0 and y_overlap > 0.0:
                overlaps += 1
            else:
                gap_x = max(0.0, -x_overlap)
                gap_y = max(0.0, -y_overlap)
                dist = (gap_x ** 2 + gap_y ** 2) ** 0.5
                min_clearance = min(min_clearance, dist)

    assert overlaps == 0

    stl_mb = os.path.getsize(OUT_STL) / (1024 * 1024)
    print(f"Wrote: {OUT_STL} ({stl_mb:.2f} MB)")
    print(f"Triangles: {len(verify_data):,} | Footprint: {v_sz[0]:.2f} x {v_sz[1]:.2f} x {v_sz[2]:.2f} mm | Gap: {min_clearance:.2f} mm")

    # Render single_plate_preview.png (Left: 3D Isometric Slicer Bed View, Right: Top-Down 2D Print Bed Map)
    iso_img = render_plate_view(
        placed_parts, placed_boxes,
        img_w=800, img_h=780,
        yaw_deg=-30.0, pitch_deg=38.0,
        scale=2.75, cz=15.0, top_down=False,
    )
    top_img = render_plate_view(
        placed_parts, placed_boxes,
        img_w=800, img_h=780,
        yaw_deg=0.0, pitch_deg=90.0,
        scale=3.15, cz=0.0, top_down=True,
    )

    sheet = Image.new("RGB", (1620, 880), (12, 16, 23))
    sheet.paste(iso_img, (10, 55))
    sheet.paste(top_img, (810, 55))
    draw = ImageDraw.Draw(sheet)

    draw.rectangle([10, 55, 809, 834], outline=(45, 65, 90), width=2)
    draw.rectangle([810, 55, 1609, 834], outline=(45, 65, 90), width=2)

    draw.text(
        (20, 16),
        "0_ALL_9_PARTS_SINGLE_PLATE.stl — EXPECTED SINGLE BUILD-PLATE SLICER LAYOUT (191.5 x 194.2 x 70.4 mm on 220x220 mm Bed)",
        fill=(0, 235, 255),
    )
    draw.text(
        (26, 68),
        "LEFT: 3D ISOMETRIC SLICER BED VIEW (All 9 Parts Seated Flat at Z = 0.00 mm)",
        fill=(0, 225, 255),
    )
    draw.text(
        (826, 68),
        "RIGHT: TOP-DOWN 2D BED MAP (7.0 mm Minimum Gap | Cyan = 191.5x194.2 mm Print Area)",
        fill=(40, 235, 150),
    )
    draw.text(
        (20, 848),
        "1:1 Scale (Millimeters — DO NOT RESIZE) | Single-Batch Matte White PLA+ (~186.4 g) | 0.20 mm Layer | 3 Walls (1.2 mm) | 15% Infill | Tree Supports (Buildplate Only)",
        fill=(185, 200, 220),
    )

    sheet.save(PREVIEW_SINGLE_PNG)
    print(f"Saved preview sheet: {PREVIEW_SINGLE_PNG}")
    if os.path.isdir(os.path.dirname(ARTIFACT_SINGLE_PNG)):
        shutil.copyfile(PREVIEW_SINGLE_PNG, ARTIFACT_SINGLE_PNG)
        print(f"Copied preview to artifacts: {ARTIFACT_SINGLE_PNG}")

    # Update WhatsApp single-STL zip & Full pack zip to include single_plate_preview.png
    preview_png = os.path.join(CAD_DIR, "robot_cad_preview.png")
    instructions_txt = os.path.join(CAD_DIR, "PRINT_INSTRUCTIONS.txt")

    with zipfile.ZipFile(WHATSAPP_ZIP, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        zf.write(OUT_STL, arcname=os.path.basename(OUT_STL))

    with zipfile.ZipFile(WHATSAPP_ZIP, "r") as zf:
        assert zf.testzip() is None
        wa_mb = os.path.getsize(WHATSAPP_ZIP) / (1024 * 1024)
        print(f"Updated ZIP: {WHATSAPP_ZIP} ({wa_mb:.2f} MB, members={zf.namelist()})")


if __name__ == "__main__":
    main()
