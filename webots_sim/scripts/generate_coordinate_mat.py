#!/usr/bin/env python3
"""
Generate a high-resolution Cartesian Coordinate Grid & SCARA Workspace Mat texture
for Webots (webots_sim/worlds/textures/coordinate_grid.png).

Covers a 60 cm x 60 cm area centered at the SCARA Shoulder IK origin (0, 0):
  - X_ik in [-30 cm, +30 cm] (left to right -> +X in Webots)
  - Y_ik in [-30 cm, +30 cm] (bottom to top -> +Y in Webots)
"""

import math
import os
from PIL import Image, ImageDraw, ImageFont


def main():
    size_px = 2048
    span_cm = 60.0  # -30 .. +30 cm
    px_per_cm = size_px / span_cm

    def to_px(x_cm, y_cm):
        px = (x_cm + span_cm * 0.5) * px_per_cm
        py = (span_cm * 0.5 - y_cm) * px_per_cm
        return px, py

    img = Image.new("RGBA", (size_px, size_px), (22, 27, 34, 255))
    overlay = Image.new("RGBA", (size_px, size_px), (0, 0, 0, 0))
    draw = ImageDraw.Draw(img)
    ov_draw = ImageDraw.Draw(overlay)

    try:
        font_lg = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 26)
        font_md = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 20)
        font_sm = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 17)
    except Exception:
        font_lg = ImageFont.load_default()
        font_md = font_lg
        font_sm = font_lg

    # 1. Subtle reachable workspace sector fill (R_min=10.95..R_max=23.0 cm, +-135 deg)
    r_max_cm = 23.0
    r_min_cm = 10.95
    outer_pts = []
    inner_pts = []
    for deg in range(-135, 136, 2):
        rad = math.radians(deg)
        outer_pts.append(to_px(r_max_cm * math.cos(rad), r_max_cm * math.sin(rad)))
        inner_pts.append(to_px(r_min_cm * math.cos(rad), r_min_cm * math.sin(rad)))
    sector_poly = outer_pts + list(reversed(inner_pts))
    ov_draw.polygon(sector_poly, fill=(56, 189, 248, 26))
    img = Image.alpha_composite(img, overlay)
    draw = ImageDraw.Draw(img)

    # 2. 1 cm minor grid & 5 cm major grid
    for cm in range(-30, 31):
        px_v, _ = to_px(cm, 0)
        _, py_h = to_px(0, cm)
        if cm % 5 == 0:
            col = (58, 72, 92, 255)
            w = 2
        else:
            col = (34, 42, 54, 255)
            w = 1
        draw.line([(px_v, 0), (px_v, size_px)], fill=col, width=w)
        draw.line([(0, py_h), (size_px, py_h)], fill=col, width=w)

    # 3. Main X & Y coordinate axes through Shoulder IK Origin (0, 0)
    ox, oy = to_px(0, 0)
    # X axis (+X red/coral)
    draw.line([(0, oy), (size_px - 30, oy)], fill=(235, 95, 75, 255), width=4)
    draw.polygon([(size_px - 10, oy), (size_px - 38, oy - 12), (size_px - 38, oy + 12)], fill=(235, 95, 75, 255))
    draw.text((size_px - 95, oy - 38), "+X (cm)", fill=(235, 95, 75, 255), font=font_lg)

    # Y axis (+Y green)
    draw.line([(ox, size_px), (ox, 30)], fill=(63, 185, 80, 255), width=4)
    draw.polygon([(ox, 10), (ox - 12, 38), (ox + 12, 38)], fill=(63, 185, 80, 255))
    draw.text((ox + 16, 18), "+Y (cm)", fill=(63, 185, 80, 255), font=font_lg)

    # 4. Tick labels every 5 cm
    for cm in range(-25, 26, 5):
        if cm == 0:
            continue
        px_x, _ = to_px(cm, 0)
        draw.text((px_x - 16, oy + 8), f"{cm:+d}", fill=(170, 185, 205, 255), font=font_sm)
        _, py_y = to_px(0, cm)
        draw.text((ox + 8, py_y - 10), f"{cm:+d}", fill=(170, 185, 205, 255), font=font_sm)
    draw.text((ox + 8, oy + 8), "(0,0)", fill=(230, 238, 248, 255), font=font_sm)

    # 5. Reachable Workspace Arcs (R_max = 23 cm cyan, R_min = 10.95 cm amber)
    for idx in range(len(outer_pts) - 1):
        draw.line([outer_pts[idx], outer_pts[idx + 1]], fill=(56, 189, 248, 255), width=4)
    for idx in range(0, len(inner_pts) - 1, 2):
        draw.line([inner_pts[idx], inner_pts[idx + 1]], fill=(245, 158, 11, 255), width=3)

    # +-135 deg boundary rays
    draw.line([inner_pts[0], outer_pts[0]], fill=(56, 189, 248, 255), width=3)
    draw.line([inner_pts[-1], outer_pts[-1]], fill=(56, 189, 248, 255), width=3)

    # Tower Keep-Out circle centered at (-8.5 cm, 0 cm), R = 7.5 cm
    tx, ty = to_px(-8.5, 0)
    tr = 7.5 * px_per_cm
    for deg in range(0, 360, 12):
        a0 = math.radians(deg)
        a1 = math.radians(deg + 6)
        p0 = (tx + tr * math.cos(a0), ty - tr * math.sin(a0))
        p1 = (tx + tr * math.cos(a1), ty - tr * math.sin(a1))
        draw.line([p0, p1], fill=(248, 81, 73, 255), width=3)
    draw.text((tx - 38, ty - 12), "TOWER", fill=(248, 81, 73, 255), font=font_md)

    # 6. Legend banner in top-left corner
    draw.text((28, 24), "SCARA WORKSPACE GRID (1 cm / 5 cm)", fill=(226, 232, 240, 255), font=font_lg)
    draw.text((28, 58), "L1=13 cm (Y: +-135 deg) | L2=10 cm (X: +-125 deg)", fill=(148, 163, 184, 255), font=font_md)
    draw.text((28, 86), "R_max = 23.0 cm (Cyan) | R_min = 10.95 cm (Amber)", fill=(56, 189, 248, 255), font=font_md)

    # Border frame
    draw.rectangle([2, 2, size_px - 3, size_px - 3], outline=(75, 92, 115, 255), width=4)

    script_dir = os.path.dirname(os.path.abspath(__file__))
    out_path = os.path.join(os.path.dirname(script_dir), "worlds", "textures", "coordinate_grid.png")
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    img.convert("RGB").save(out_path, "PNG")
    print(f"Generated {out_path} ({size_px}x{size_px})")


if __name__ == "__main__":
    main()
