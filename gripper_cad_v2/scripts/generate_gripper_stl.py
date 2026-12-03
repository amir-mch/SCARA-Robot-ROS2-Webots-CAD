#!/usr/bin/env python3
"""
Watertight Binary STL Generator for SCARA Parallel Rack-and-Pinion Gripper (V2).
Generates 3D-printable STL files (in millimeters) for all 5 modular parts plus
a full assembled preview in gripper_cad_v2/stl/.
"""

import math
import os
import struct
import numpy as np


def _poly_area(pts):
    x = [p[0] for p in pts]
    y = [p[1] for p in pts]
    return 0.5 * sum(x[i] * y[(i + 1) % len(pts)] - x[(i + 1) % len(pts)] * y[i] for i in range(len(pts)))


def _point_in_tri(p, a, b, c):
    def sign(p1, p2, p3):
        return (p1[0] - p3[0]) * (p2[1] - p3[1]) - (p2[0] - p3[0]) * (p1[1] - p3[1])
    d1 = sign(p, a, b)
    d2 = sign(p, b, c)
    d3 = sign(p, c, a)
    has_neg = (d1 < -1e-9) or (d2 < -1e-9) or (d3 < -1e-9)
    has_pos = (d1 > 1e-9) or (d2 > 1e-9) or (d3 > 1e-9)
    return not (has_neg and has_pos)


def ear_clip_triangulate(pts):
    """Triangulate a simple 2D polygon (CCW) into triangle vertex triples."""
    poly = list(pts)
    if _poly_area(poly) < 0:
        poly.reverse()

    tris = []
    guard = 0
    while len(poly) > 3 and guard < 5000:
        guard += 1
        n = len(poly)
        clipped = False
        for i in range(n):
            a = poly[(i - 1) % n]
            b = poly[i]
            c = poly[(i + 1) % n]
            cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
            if cross <= 1e-9:
                continue
            if any(_point_in_tri(poly[j], a, b, c) for j in range(n) if j not in ((i - 1) % n, i, (i + 1) % n)):
                continue
            tris.append((a, b, c))
            poly.pop(i)
            clipped = True
            break
        if not clipped:
            break
    if len(poly) == 3:
        tris.append((poly[0], poly[1], poly[2]))
    return tris


def extrude_polygon(pts_2d, z0, z1):
    """Extrude a simple 2D polygon from z0 to z1 into watertight triangles."""
    poly = list(pts_2d)
    if _poly_area(poly) < 0:
        poly.reverse()

    cap_tris = ear_clip_triangulate(poly)
    tris = []
    # Top cap (+Z)
    for a, b, c in cap_tris:
        tris.append(((a[0], a[1], z1), (b[0], b[1], z1), (c[0], c[1], z1)))
    # Bottom cap (-Z)
    for a, b, c in cap_tris:
        tris.append(((a[0], a[1], z0), (c[0], c[1], z0), (b[0], b[1], z0)))
    # Side walls
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        p00 = (x0, y0, z0)
        p10 = (x1, y1, z0)
        p11 = (x1, y1, z1)
        p01 = (x0, y0, z1)
        tris.append((p00, p10, p11))
        tris.append((p00, p11, p01))
    return tris


def make_box(cx, cy, cz, sx, sy, sz):
    """Create a watertight axis-aligned box centered at (cx, cy, cz)."""
    x0, x1 = cx - sx * 0.5, cx + sx * 0.5
    y0, y1 = cy - sy * 0.5, cy + sy * 0.5
    z0, z1 = cz - sz * 0.5, cz + sz * 0.5
    return extrude_polygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], z0, z1)


def make_cylinder(cx, cy, z0, z1, radius, segments=32):
    """Create a watertight cylinder along Z from z0 to z1."""
    pts = [
        (cx + radius * math.cos(2 * math.pi * i / segments),
         cy + radius * math.sin(2 * math.pi * i / segments))
        for i in range(segments)
    ]
    return extrude_polygon(pts, z0, z1)


def make_annulus(cx, cy, z0, z1, r_in, r_out, segments=32):
    """Create a watertight hollow ring/collar along Z from z0 to z1."""
    tris = []
    for i in range(segments):
        a0 = 2.0 * math.pi * i / segments
        a1 = 2.0 * math.pi * (i + 1) / segments
        c0, s0 = math.cos(a0), math.sin(a0)
        c1, s1 = math.cos(a1), math.sin(a1)

        i0 = (cx + r_in * c0, cy + r_in * s0)
        i1 = (cx + r_in * c1, cy + r_in * s1)
        o0 = (cx + r_out * c0, cy + r_out * s0)
        o1 = (cx + r_out * c1, cy + r_out * s1)

        # Top (+Z)
        tris.append(((i0[0], i0[1], z1), (o0[0], o0[1], z1), (o1[0], o1[1], z1)))
        tris.append(((i0[0], i0[1], z1), (o1[0], o1[1], z1), (i1[0], i1[1], z1)))
        # Bottom (-Z)
        tris.append(((i0[0], i0[1], z0), (o1[0], o1[1], z0), (o0[0], o0[1], z0)))
        tris.append(((i0[0], i0[1], z0), (i1[0], i1[1], z0), (o1[0], o1[1], z0)))
        # Outer wall
        tris.append(((o0[0], o0[1], z0), (o1[0], o1[1], z0), (o1[0], o1[1], z1)))
        tris.append(((o0[0], o0[1], z0), (o1[0], o1[1], z1), (o0[0], o0[1], z1)))
        # Inner wall
        tris.append(((i0[0], i0[1], z0), (i1[0], i1[1], z1), (i1[0], i1[1], z0)))
        tris.append(((i0[0], i0[1], z0), (i0[0], i0[1], z1), (i1[0], i1[1], z1)))
    return tris


def translate_tris(tris, dx, dy, dz):
    return [((a[0] + dx, a[1] + dy, a[2] + dz),
             (b[0] + dx, b[1] + dy, b[2] + dz),
             (c[0] + dx, c[1] + dy, c[2] + dz)) for a, b, c in tris]


def write_binary_stl(path, tris, header_text="SCARA Parallel Gripper V2"):
    arr = np.asarray(tris, dtype=np.float32)  # (N, 3, 3)
    v0 = arr[:, 0, :]
    v1 = arr[:, 1, :]
    v2 = arr[:, 2, :]
    normals = np.cross(v1 - v0, v2 - v0)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    norms[norms == 0] = 1.0
    normals = normals / norms

    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        header = header_text.encode("ascii", errors="ignore")[:80].ljust(80, b"\0")
        f.write(header)
        f.write(struct.pack("<I", len(arr)))
        for i in range(len(arr)):
            f.write(struct.pack("<3f", *normals[i]))
            f.write(struct.pack("<3f", *v0[i]))
            f.write(struct.pack("<3f", *v1[i]))
            f.write(struct.pack("<3f", *v2[i]))
            f.write(struct.pack("<H", 0))


# ============================================================================
# PART BUILDERS (all units in mm)
# ============================================================================
def build_housing_top():
    """64 x 34 x 20 mm top housing with MG90S pocket, dual linear rail channels, and coaxial wrist boss."""
    tris = []
    # Top cap (z = 16..20 mm) with coaxial wrist boss (z = 20..24 mm, hollow M2.5)
    tris += make_box(0, 0, 18.0, 64.0, 34.0, 4.0)
    tris += make_annulus(0, 0, 20.0, 24.0, 1.3, 8.0, segments=32)

    # Side outer walls (y = +-15.5, z = 0..16)
    tris += make_box(0,  15.1, 8.0, 64.0, 3.8, 16.0)
    tris += make_box(0, -15.1, 8.0, 64.0, 3.8, 16.0)

    # Upper servo housing walls (z = 9..16) framing 23.2 x 12.6 mm MG90S pocket
    tris += make_box(-21.8, 0, 12.5, 20.4, 26.4, 7.0)
    tris += make_box( 21.8, 0, 12.5, 20.4, 26.4, 7.0)
    tris += make_box(0,  9.75, 12.5, 23.2, 6.9, 7.0)
    tris += make_box(0, -9.75, 12.5, 23.2, 6.9, 7.0)

    # Inner guide dividers separating pinion chamber from rail channels (z = 0..9)
    tris += make_box(-18.0, 0, 4.5, 16.0, 14.0, 9.0)
    tris += make_box( 18.0, 0, 4.5, 16.0, 14.0, 9.0)
    return tris


def build_housing_bottom():
    """64 x 34 x 6 mm bottom retaining plate with central pinion support boss."""
    tris = []
    tris += make_box(0, 0, -3.0, 64.0, 34.0, 6.0)
    tris += make_cylinder(0, 0, 0.0, 2.0, 2.4, segments=24)
    return tris


def build_pinion_gear():
    """14-tooth Module 1.0 spur pinion (pitch dia 14 mm, OD 16 mm, height 8 mm, 5 mm bore)."""
    z_teeth = 14
    mod = 1.0
    rp = (mod * z_teeth) * 0.5   # 7.0 mm
    ra = rp + mod                # 8.0 mm
    rf = rp - 1.25 * mod         # 5.75 mm
    dtheta = 2.0 * math.pi / z_teeth

    pts = []
    for i in range(z_teeth):
        a0 = i * dtheta
        a1 = a0 + 0.18 * dtheta
        a2 = a0 + 0.30 * dtheta
        a3 = a0 + 0.52 * dtheta
        a4 = a0 + 0.64 * dtheta
        pts.extend([
            (rf * math.cos(a0), rf * math.sin(a0)),
            (rf * math.cos(a1), rf * math.sin(a1)),
            (ra * math.cos(a2), ra * math.sin(a2)),
            (ra * math.cos(a3), ra * math.sin(a3)),
            (rf * math.cos(a4), rf * math.sin(a4)),
        ])

    # Extrude gear body from z=0.5 to z=8.5, plus hollow hub collar for 5mm spline
    tris = extrude_polygon(pts, 0.5, 8.5)
    tris += make_annulus(0, 0, 0.5, 9.5, 2.5, 4.5, segments=24)
    return tris


def build_sliding_jaw(is_left=True):
    """
    Linear rack-and-finger slider (48 mm rack with 9 Module 1.0 teeth +
    48 mm downward parallel finger with V-groove gripping pad).
    """
    s = 1.0 if is_left else -1.0
    rack_l = 48.0
    rail_w = 5.8
    rail_h = 7.6
    pitch = math.pi * 1.0  # 3.14159 mm
    tooth_h = 2.25

    # Build 2D profile of slider + rack teeth in XY plane
    y_outer = s * (rail_w * 0.5)
    y_base = -s * (rail_w * 0.5)
    y_tip = y_base - s * tooth_h

    pts = [
        (-rack_l * 0.5, y_outer),
        ( rack_l * 0.5, y_outer),
    ]
    # Add rack teeth along inner edge from +X to -X
    ks = list(range(4, -5, -1))
    for k in ks:
        xc = k * pitch
        pts.extend([
            (xc + pitch * 0.35, y_base),
            (xc + pitch * 0.16, y_tip),
            (xc - pitch * 0.16, y_tip),
            (xc - pitch * 0.35, y_base),
        ])
    pts.append((-rack_l * 0.5, y_base))

    tris = extrude_polygon(pts, 0.6, 0.6 + rail_h)

    # Downward parallel finger attached at outer end (+s * X)
    end_x = s * (rack_l * 0.5 - 5.0)
    # Offset downward arm + V-groove pad
    tris += make_box(end_x, 0.0, -24.0, 10.0, 12.0, 48.0)
    # V-groove side gripping ridges on inner face (-s * X)
    ridge_x = end_x - s * 5.8
    tris += make_box(ridge_x,  4.0, -40.0, 1.8, 3.0, 16.0)
    tris += make_box(ridge_x, -4.0, -40.0, 1.8, 3.0, 16.0)
    return tris


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    stl_dir = os.path.join(os.path.dirname(script_dir), "stl")

    h_top = build_housing_top()
    h_bot = build_housing_bottom()
    pinion = build_pinion_gear()
    jaw_l = build_sliding_jaw(is_left=True)
    jaw_r = build_sliding_jaw(is_left=False)

    write_binary_stl(os.path.join(stl_dir, "01_Housing_Top.stl"), h_top, "01_Housing_Top")
    write_binary_stl(os.path.join(stl_dir, "02_Housing_Bottom.stl"), h_bot, "02_Housing_Bottom")
    write_binary_stl(os.path.join(stl_dir, "03_Pinion_Gear.stl"), pinion, "03_Pinion_Gear")
    write_binary_stl(os.path.join(stl_dir, "04_Jaw_Left.stl"), jaw_l, "04_Jaw_Left")
    write_binary_stl(os.path.join(stl_dir, "05_Jaw_Right.stl"), jaw_r, "05_Jaw_Right")

    # Assembled preview (jaws positioned at y = +-10.2 mm in rail channels)
    assembled = (
        h_top
        + h_bot
        + pinion
        + translate_tris(jaw_l, 8.0,  10.2, 0.0)
        + translate_tris(jaw_r, -8.0, -10.2, 0.0)
    )
    write_binary_stl(os.path.join(stl_dir, "00_Full_Assembly_Preview.stl"), assembled, "00_Full_Assembly_Preview")

    print(f"Generated 6 STL files in {stl_dir}")


if __name__ == "__main__":
    main()
