#!/usr/bin/env python3
"""
Parametric Webots R2025a PROTO generator for the physical SCARA robot.
Reads dimensions (in mm) from webots_sim/dimensions.json and generates
webots_sim/protos/ScaraRobot.proto.
"""

import json
import math
import os


def mm(val_mm):
    """Convert millimeters to meters."""
    return float(val_mm) / 1000.0


def fmt(val):
    """Format a float cleanly for VRML."""
    return f"{val:.6f}".rstrip("0").rstrip(".") if "." in f"{val:.6f}" else str(val)


def make_strut(p1, p2, width, thickness, appearance, indent="          "):
    """Create a Transform+Shape Box connecting 2D points p1=(x1,y1) and p2=(x2,y2) at z=0."""
    x1, y1 = p1
    x2, y2 = p2
    dx = x2 - x1
    dy = y2 - y1
    length = math.hypot(dx, dy)
    cx = 0.5 * (x1 + x2)
    cy = 0.5 * (y1 + y2)
    angle = math.atan2(dy, dx)
    return (
        f"{indent}Transform {{\n"
        f"{indent}  translation {fmt(cx)} {fmt(cy)} 0\n"
        f"{indent}  rotation 0 0 1 {fmt(angle)}\n"
        f"{indent}  children [\n"
        f"{indent}    Shape {{\n"
        f"{indent}      appearance {appearance}\n"
        f"{indent}      geometry Box {{ size {fmt(length)} {fmt(width)} {fmt(thickness)} }}\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
    )


def make_chamfered_prism_ifs(half_w, chamfer, z_min, z_max, appearance, indent="        "):
    """Create an extruded octagonal prism (square with 45-deg corner chamfers) via IndexedFaceSet."""
    hw = half_w
    ch = chamfer
    pts_2d = [
        (hw, hw - ch),
        (hw - ch, hw),
        (-hw + ch, hw),
        (-hw, hw - ch),
        (-hw, -hw + ch),
        (-hw + ch, -hw),
        (hw - ch, -hw),
        (hw, -hw + ch),
    ]
    coord_lines = []
    for z_val in (z_min, z_max):
        for px, py in pts_2d:
            coord_lines.append(f"{indent}          {fmt(px)} {fmt(py)} {fmt(z_val)},")
    coords_str = "\n".join(coord_lines)

    # Top cap (CCW from +Z), bottom cap (CCW from -Z), and 8 side quads
    indices = [
        "8 9 10 11 12 13 14 15 -1,",
        "7 6 5 4 3 2 1 0 -1,",
    ]
    for i in range(8):
        j = (i + 1) % 8
        indices.append(f"{i} {j} {j + 8} {i + 8} -1,")
    idx_str = f"\n{indent}        ".join(indices)

    return (
        f"{indent}Shape {{\n"
        f"{indent}  appearance {appearance}\n"
        f"{indent}  geometry IndexedFaceSet {{\n"
        f"{indent}    coord Coordinate {{\n"
        f"{indent}      point [\n"
        f"{coords_str}\n"
        f"{indent}      ]\n"
        f"{indent}    }}\n"
        f"{indent}    coordIndex [\n"
        f"{indent}        {idx_str}\n"
        f"{indent}    ]\n"
        f"{indent}    creaseAngle 0.2\n"
        f"{indent}  }}\n"
        f"{indent}}}\n"
    )


def make_nema17(x, y, z, flip_z=False, indent="        "):
    """Create a realistic NEMA-17 stepper motor (42x42x40 mm, chamfered corners) centered at (x, y, z)."""
    rot = "1 0 0 3.141593" if flip_z else "0 0 1 0"
    screw_heads = ""
    for sx in (-0.0155, 0.0155):
        for sy in (-0.0155, 0.0155):
            screw_heads += (
                f"{indent}    Transform {{\n"
                f"{indent}      translation {fmt(sx)} {fmt(sy)} 0.0206\n"
                f"{indent}      children [\n"
                f"{indent}        Shape {{\n"
                f"{indent}          appearance USE DarkSteel\n"
                f"{indent}          geometry Cylinder {{ height 0.0014 radius 0.0022 }}\n"
                f"{indent}        }}\n"
                f"{indent}      ]\n"
                f"{indent}    }}\n"
            )

    return (
        f"{indent}Transform {{\n"
        f"{indent}  translation {fmt(x)} {fmt(y)} {fmt(z)}\n"
        f"{indent}  rotation {rot}\n"
        f"{indent}  children [\n"
        f"{indent}    # Bottom aluminum endcap (-20..-12 mm)\n"
        f"{make_chamfered_prism_ifs(0.021, 0.004, -0.020, -0.012, 'USE AluminumSilver', indent + '    ')}"
        f"{indent}    # Laminated dark steel stator body (-12..+12 mm)\n"
        f"{make_chamfered_prism_ifs(0.021, 0.004, -0.012, 0.012, 'USE StepperBody', indent + '    ')}"
        f"{indent}    # Top aluminum endcap (+12..+20 mm)\n"
        f"{make_chamfered_prism_ifs(0.021, 0.004, 0.012, 0.020, 'USE AluminumSilver', indent + '    ')}"
        f"{indent}    # White 4-pin JST-PH connector block on side\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation -0.0215 0 -0.014\n"
        f"{indent}      children [\n"
        f"{indent}        Shape {{\n"
        f"{indent}          appearance USE ConnectorWhite\n"
        f"{indent}          geometry Box {{ size 0.005 0.012 0.006 }}\n"
        f"{indent}        }}\n"
        f"{indent}      ]\n"
        f"{indent}    }}\n"
        f"{indent}    # 4 corner M3 mounting screws\n"
        f"{screw_heads}"
        f"{indent}    # Circular pilot boss (22 mm dia x 2 mm)\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0 0 0.021\n"
        f"{indent}      children [\n"
        f"{indent}        Shape {{\n"
        f"{indent}          appearance USE AluminumSilver\n"
        f"{indent}          geometry Cylinder {{ height 0.002 radius 0.011 }}\n"
        f"{indent}        }}\n"
        f"{indent}      ]\n"
        f"{indent}    }}\n"
        f"{indent}    # 5 mm chrome output shaft (22 mm long)\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0 0 0.031\n"
        f"{indent}      children [\n"
        f"{indent}        Shape {{\n"
        f"{indent}          appearance USE ChromeSteel\n"
        f"{indent}          geometry Cylinder {{ height 0.022 radius 0.0025 }}\n"
        f"{indent}        }}\n"
        f"{indent}      ]\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
    )


def make_micro_servo(x, y, z, rot_str="0 0 1 0", body_app="USE BlackPLA", indent="                        "):
    """
    Create a detailed micro/mini servo (SG90/MG90S style) with output shaft
    aligned along +X in local servo coordinates (rotatable via rot_str) at (x, y, z).
    """
    return (
        f"{indent}Transform {{\n"
        f"{indent}  translation {fmt(x)} {fmt(y)} {fmt(z)}\n"
        f"{indent}  rotation {rot_str}\n"
        f"{indent}  children [\n"
        f"{indent}    # Main servo body (offset -3mm in Z so shaft axis is at y=0, z=0)\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0 0 -0.003\n"
        f"{indent}      children [\n"
        f"{indent}        Shape {{\n"
        f"{indent}          appearance {body_app}\n"
        f"{indent}          geometry Box {{ size 0.022 0.013 0.022 }}\n"
        f"{indent}        }}\n"
        f"{indent}      ]\n"
        f"{indent}    }}\n"
        f"{indent}    # Mounting flanges & 2 M2 screws\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation -0.003 0 -0.003\n"
        f"{indent}      children [\n"
        f"{indent}        Shape {{\n"
        f"{indent}          appearance {body_app}\n"
        f"{indent}          geometry Box {{ size 0.0025 0.013 0.032 }}\n"
        f"{indent}        }}\n"
        f"{indent}      ]\n"
        f"{indent}    }}\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation -0.003 0 0.011\n"
        f"{indent}      rotation 0 1 0 1.570796\n"
        f"{indent}      children [ Shape {{ appearance USE ChromeSteel geometry Cylinder {{ height 0.004 radius 0.0012 }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation -0.003 0 -0.017\n"
        f"{indent}      rotation 0 1 0 1.570796\n"
        f"{indent}      children [ Shape {{ appearance USE ChromeSteel geometry Cylinder {{ height 0.004 radius 0.0012 }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    # Gearbox cap & circular output boss\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0.012 0 -0.001\n"
        f"{indent}      children [\n"
        f"{indent}        Shape {{\n"
        f"{indent}          appearance USE BlackPLA\n"
        f"{indent}          geometry Box {{ size 0.003 0.012 0.014 }}\n"
        f"{indent}        }}\n"
        f"{indent}      ]\n"
        f"{indent}    }}\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0.014 0 0\n"
        f"{indent}      rotation 0 1 0 1.570796\n"
        f"{indent}      children [ Shape {{ appearance USE BlackPLA geometry Cylinder {{ height 0.003 radius 0.0055 }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    # Output spline shaft & white servo horn hub\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0.0165 0 0\n"
        f"{indent}      rotation 0 1 0 1.570796\n"
        f"{indent}      children [ Shape {{ appearance USE ChromeSteel geometry Cylinder {{ height 0.005 radius 0.0024 }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0.0175 0 0\n"
        f"{indent}      rotation 0 1 0 1.570796\n"
        f"{indent}      children [ Shape {{ appearance USE ConnectorWhite geometry Cylinder {{ height 0.002 radius 0.0048 }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
    )


def make_jaw_geometry(side_sign, jaw_len, jaw_thick, gear_r, is_servo_driven=True, indent="                "):
    """
    Build one curved C-shaped yellow pincer jaw in its local joint frame.
    Joint pivot is at (0, 0, 0), rotation axis is X (1 0 0).
    side_sign: +1 for +Y (left, servo-driven), -1 for -Y (right, bearing-mounted).
    """
    s = side_sign
    # 14 meshing spur gear teeth; right jaw offset by half tooth pitch (pi/14) to interlock at y=0
    num_teeth = 14
    phase_offset = 0.0 if s > 0 else (math.pi / num_teeth)
    teeth_str = ""
    for i in range(num_teeth):
        ang = 2.0 * math.pi * i / num_teeth + phase_offset
        ty = (gear_r + 0.0009) * math.cos(ang)
        tz = (gear_r + 0.0009) * math.sin(ang)
        teeth_str += (
            f"{indent}Transform {{\n"
            f"{indent}  translation 0 {fmt(ty)} {fmt(tz)}\n"
            f"{indent}  rotation 1 0 0 {fmt(ang)}\n"
            f"{indent}  children [\n"
            f"{indent}    Shape {{\n"
            f"{indent}      appearance USE YellowPLA\n"
            f"{indent}      geometry Box {{ size {fmt(jaw_thick * 0.78)} 0.0026 0.0024 }}\n"
            f"{indent}    }}\n"
            f"{indent}  ]\n"
            f"{indent}}}\n"
        )

    # Curved C-shape composed of 3 connected segments + smooth cylindrical knuckle bends
    seg1_len = jaw_len * 0.42
    seg1_ang = s * 0.62
    y1 = s * (seg1_len * 0.5 * math.sin(0.62))
    z1 = -(seg1_len * 0.5 * math.cos(0.62))

    e1_y = s * (seg1_len * math.sin(0.62))
    e1_z = -(seg1_len * math.cos(0.62))

    seg2_len = jaw_len * 0.34
    y2 = e1_y
    z2 = e1_z - seg2_len * 0.5
    e2_y = e1_y
    e2_z = e1_z - seg2_len

    seg3_len = jaw_len * 0.38
    y3 = e2_y - s * (seg3_len * 0.45 * math.sin(0.55))
    z3 = e2_z - (seg3_len * 0.5 * math.cos(0.55))

    tip_y = e2_y - s * (seg3_len * 0.85 * math.sin(0.55))
    tip_z = e2_z - (seg3_len * 0.85 * math.cos(0.55))

    if is_servo_driven:
        pivot_hardware_str = (
            f"{indent}# Flush central mounting screw on servo-driven jaw (servo horn recessed behind jaw)\n"
            f"{indent}Transform {{\n"
            f"{indent}  rotation 0 1 0 1.570796\n"
            f"{indent}  children [\n"
            f"{indent}    Shape {{\n"
            f"{indent}      appearance USE ChromeSteel\n"
            f"{indent}      geometry Cylinder {{ height {fmt(jaw_thick * 0.92)} radius 0.0018 }}\n"
            f"{indent}    }}\n"
            f"{indent}  ]\n"
            f"{indent}}}\n"
        )
    else:
        pivot_hardware_str = (
            f"{indent}# Miniature ball bearing & M3 bolt on bearing-mounted jaw\n"
            f"{indent}Transform {{\n"
            f"{indent}  rotation 0 1 0 1.570796\n"
            f"{indent}  children [\n"
            f"{indent}    Shape {{\n"
            f"{indent}      appearance USE AluminumSilver\n"
            f"{indent}      geometry Cylinder {{ height {fmt(jaw_thick * 0.96)} radius 0.0050 }}\n"
            f"{indent}    }}\n"
            f"{indent}    Shape {{\n"
            f"{indent}      appearance USE DarkSteel\n"
            f"{indent}      geometry Cylinder {{ height {fmt(jaw_thick * 1.00)} radius 0.0038 }}\n"
            f"{indent}    }}\n"
            f"{indent}    Shape {{\n"
            f"{indent}      appearance USE ChromeSteel\n"
            f"{indent}      geometry Cylinder {{ height {fmt(jaw_thick * 1.25)} radius 0.0024 }}\n"
            f"{indent}    }}\n"
            f"{indent}  ]\n"
            f"{indent}}}\n"
        )

    return (
        f"{indent}# Gear hub\n"
        f"{indent}Transform {{\n"
        f"{indent}  rotation 0 1 0 1.570796\n"
        f"{indent}  children [\n"
        f"{indent}    Shape {{\n"
        f"{indent}      appearance USE YellowPLA\n"
        f"{indent}      geometry Cylinder {{ height {fmt(jaw_thick * 0.85)} radius {fmt(gear_r * 0.94)} }}\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
        f"{pivot_hardware_str}"
        f"{teeth_str}"
        f"{indent}# Upper flared arm\n"
        f"{indent}Transform {{\n"
        f"{indent}  translation 0 {fmt(y1)} {fmt(z1)}\n"
        f"{indent}  rotation 1 0 0 {fmt(seg1_ang)}\n"
        f"{indent}  children [\n"
        f"{indent}    Shape {{\n"
        f"{indent}      appearance USE YellowPLA\n"
        f"{indent}      geometry Box {{ size {fmt(jaw_thick)} 0.011 {fmt(seg1_len)} }}\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
        f"{indent}# Smooth knuckle bend 1\n"
        f"{indent}Transform {{\n"
        f"{indent}  translation 0 {fmt(e1_y)} {fmt(e1_z)}\n"
        f"{indent}  rotation 0 1 0 1.570796\n"
        f"{indent}  children [\n"
        f"{indent}    Shape {{\n"
        f"{indent}      appearance USE YellowPLA\n"
        f"{indent}      geometry Cylinder {{ height {fmt(jaw_thick)} radius 0.0055 }}\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
        f"{indent}# Outer vertical knuckle\n"
        f"{indent}Transform {{\n"
        f"{indent}  translation 0 {fmt(y2)} {fmt(z2)}\n"
        f"{indent}  children [\n"
        f"{indent}    Shape {{\n"
        f"{indent}      appearance USE YellowPLA\n"
        f"{indent}      geometry Box {{ size {fmt(jaw_thick)} 0.011 {fmt(seg2_len)} }}\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
        f"{indent}# Smooth knuckle bend 2\n"
        f"{indent}Transform {{\n"
        f"{indent}  translation 0 {fmt(e2_y)} {fmt(e2_z)}\n"
        f"{indent}  rotation 0 1 0 1.570796\n"
        f"{indent}  children [\n"
        f"{indent}    Shape {{\n"
        f"{indent}      appearance USE YellowPLA\n"
        f"{indent}      geometry Cylinder {{ height {fmt(jaw_thick)} radius 0.0055 }}\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
        f"{indent}# Lower inward finger\n"
        f"{indent}Transform {{\n"
        f"{indent}  translation 0 {fmt(y3)} {fmt(z3)}\n"
        f"{indent}  rotation 1 0 0 {fmt(-s * 0.55)}\n"
        f"{indent}  children [\n"
        f"{indent}    Shape {{\n"
        f"{indent}      appearance USE YellowPLA\n"
        f"{indent}      geometry Box {{ size {fmt(jaw_thick)} 0.010 {fmt(seg3_len)} }}\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
        f"{indent}# Inner gripping pad\n"
        f"{indent}Transform {{\n"
        f"{indent}  translation 0 {fmt(tip_y)} {fmt(tip_z)}\n"
        f"{indent}  children [\n"
        f"{indent}    Shape {{\n"
        f"{indent}      appearance USE YellowPLA\n"
        f"{indent}      geometry Box {{ size {fmt(jaw_thick * 1.1)} 0.007 0.014 }}\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
        f"{indent}# Horizontal silver guide pin on outer knuckle (Rec2.mp4)\n"
        f"{indent}Transform {{\n"
        f"{indent}  translation {fmt(jaw_thick * 0.5 + 0.004)} {fmt(y2)} {fmt(z2 + 0.006)}\n"
        f"{indent}  rotation 0 1 0 1.570796\n"
        f"{indent}  children [\n"
        f"{indent}    Shape {{\n"
        f"{indent}      appearance USE ChromeSteel\n"
        f"{indent}      geometry Cylinder {{ height 0.012 radius 0.0014 }}\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
    )


def make_gt2_motor_pulley(x, y, z, radius, belt_h, indent="            "):
    """Create a 20T aluminum GT2 timing pulley with flanges and tooth grooves at (x, y, z)."""
    flange_r = radius + 0.0018
    flange_z = belt_h * 0.5 + 0.0009
    hub_z = -flange_z - 0.0022
    teeth_str = ""
    num_teeth = 12
    for i in range(num_teeth):
        ang = 2.0 * math.pi * i / num_teeth
        tx = radius * math.cos(ang)
        ty = radius * math.sin(ang)
        teeth_str += (
            f"{indent}    Transform {{\n"
            f"{indent}      translation {fmt(tx)} {fmt(ty)} 0\n"
            f"{indent}      rotation 0 0 1 {fmt(ang)}\n"
            f"{indent}      children [\n"
            f"{indent}        Shape {{\n"
            f"{indent}          appearance USE DarkSteel\n"
            f"{indent}          geometry Box {{ size 0.0008 0.0012 {fmt(belt_h + 0.0005)} }}\n"
            f"{indent}        }}\n"
            f"{indent}      ]\n"
            f"{indent}    }}\n"
        )
    return (
        f"{indent}Transform {{\n"
        f"{indent}  translation {fmt(x)} {fmt(y)} {fmt(z)}\n"
        f"{indent}  children [\n"
        f"{indent}    # Pulley toothed body\n"
        f"{indent}    Shape {{\n"
        f"{indent}      appearance USE AluminumSilver\n"
        f"{indent}      geometry Cylinder {{ height {fmt(belt_h + 0.001)} radius {fmt(radius)} }}\n"
        f"{indent}    }}\n"
        f"{teeth_str}"
        f"{indent}    # Lower & upper flanges\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0 0 {fmt(-flange_z)}\n"
        f"{indent}      children [ Shape {{ appearance USE AluminumSilver geometry Cylinder {{ height 0.0014 radius {fmt(flange_r)} }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0 0 {fmt(flange_z)}\n"
        f"{indent}      children [ Shape {{ appearance USE AluminumSilver geometry Cylinder {{ height 0.0014 radius {fmt(flange_r)} }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    # Bottom set-screw hub\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0 0 {fmt(hub_z)}\n"
        f"{indent}      children [\n"
        f"{indent}        Shape {{ appearance USE AluminumSilver geometry Cylinder {{ height 0.004 radius {fmt(radius * 1.04)} }} }}\n"
        f"{indent}        Transform {{\n"
        f"{indent}          translation {fmt(radius * 1.04)} 0 0\n"
        f"{indent}          rotation 0 1 0 1.570796\n"
        f"{indent}          children [ Shape {{ appearance USE DarkSteel geometry Cylinder {{ height 0.002 radius 0.0014 }} }} ]\n"
        f"{indent}        }}\n"
        f"{indent}      ]\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
    )


def make_coaxial_pulley_tier(z_local, radius, belt_h, indent="                  "):
    """Create one tier of the coaxial 2-tier black 3D-printed toothed pulley."""
    flange_r = radius + 0.0022
    flange_z = belt_h * 0.5 + 0.0010
    teeth_str = ""
    num_teeth = 24
    for i in range(num_teeth):
        ang = 2.0 * math.pi * i / num_teeth
        tx = (radius + 0.0004) * math.cos(ang)
        ty = (radius + 0.0004) * math.sin(ang)
        teeth_str += (
            f"{indent}    Transform {{\n"
            f"{indent}      translation {fmt(tx)} {fmt(ty)} 0\n"
            f"{indent}      rotation 0 0 1 {fmt(ang)}\n"
            f"{indent}      children [\n"
            f"{indent}        Shape {{\n"
            f"{indent}          appearance USE BlackPLA\n"
            f"{indent}          geometry Box {{ size 0.0010 0.0018 {fmt(belt_h + 0.001)} }}\n"
            f"{indent}        }}\n"
            f"{indent}      ]\n"
            f"{indent}    }}\n"
        )
    return (
        f"{indent}Transform {{\n"
        f"{indent}  translation 0 0 {fmt(z_local)}\n"
        f"{indent}  children [\n"
        f"{indent}    Shape {{\n"
        f"{indent}      appearance USE BlackPLA\n"
        f"{indent}      geometry Cylinder {{ height {fmt(belt_h + 0.0015)} radius {fmt(radius)} }}\n"
        f"{indent}    }}\n"
        f"{teeth_str}"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0 0 {fmt(-flange_z)}\n"
        f"{indent}      children [ Shape {{ appearance USE BlackPLA geometry Cylinder {{ height 0.0016 radius {fmt(flange_r)} }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0 0 {fmt(flange_z)}\n"
        f"{indent}      children [ Shape {{ appearance USE BlackPLA geometry Cylinder {{ height 0.0016 radius {fmt(flange_r)} }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
    )


def make_timing_belt(p1, r1, p2, r2, z, belt_h, belt_t, indent="            "):
    """
    Create a closed-loop toothed timing belt connecting motor pulley (p1, r1)
    to coaxial shoulder pulley (p2, r2) at height z.
    """
    x1, y1 = p1
    x2, y2 = p2
    dx = x2 - x1
    dy = y2 - y1
    d = math.hypot(dx, dy)
    alpha = math.atan2(dy, dx)
    r1_mid = r1 + belt_t * 0.5
    r2_mid = r2 + belt_t * 0.5
    cos_b = max(-1.0, min(1.0, (r2_mid - r1_mid) / d))
    beta = math.acos(cos_b)

    out = f"{indent}# Closed-loop GT2 toothed timing belt at z={fmt(z)}\n"

    # Two straight external tangent runs
    phi_pos = alpha + beta
    phi_neg = alpha - beta
    for phi in (phi_pos, phi_neg):
        t1x = x1 + r1_mid * math.cos(phi)
        t1y = y1 + r1_mid * math.sin(phi)
        t2x = x2 + r2_mid * math.cos(phi)
        t2y = y2 + r2_mid * math.sin(phi)
        out += make_strut((t1x, t1y), (t2x, t2y), belt_t, belt_h, "USE BeltRubber", indent)

        # Add inner teeth ribs along the straight run (every 4 mm)
        run_len = math.hypot(t2x - t1x, t2y - t1y)
        run_ang = math.atan2(t2y - t1y, t2x - t1x)
        # Inward normal toward belt interior
        inward_x = -math.cos(phi)
        inward_y = -math.sin(phi)
        num_ribs = max(2, int(run_len / 0.0045))
        for k in range(1, num_ribs):
            frac = k / float(num_ribs)
            rx = t1x + (t2x - t1x) * frac + inward_x * (belt_t * 0.45)
            ry = t1y + (t2y - t1y) * frac + inward_y * (belt_t * 0.45)
            out += (
                f"{indent}Transform {{\n"
                f"{indent}  translation {fmt(rx)} {fmt(ry)} 0\n"
                f"{indent}  rotation 0 0 1 {fmt(run_ang)}\n"
                f"{indent}  children [\n"
                f"{indent}    Shape {{\n"
                f"{indent}      appearance USE BeltRubber\n"
                f"{indent}      geometry Box {{ size 0.0014 {fmt(belt_t * 0.6)} {fmt(belt_h)} }}\n"
                f"{indent}    }}\n"
                f"{indent}  ]\n"
                f"{indent}}}\n"
            )

    # Wrap arc around motor pulley (back side: from phi_pos around alpha+pi to phi_neg)
    # Note: phi_pos = alpha + beta, phi_neg = alpha - beta. Back arc goes from alpha+beta to alpha+2*pi-beta
    def add_arc(cx, cy, r_mid, start_ang, end_ang, segments):
        arc_str = ""
        d_ang = (end_ang - start_ang) / float(segments)
        for s_idx in range(segments):
            a0 = start_ang + s_idx * d_ang
            a1 = a0 + d_ang
            p_a = (cx + r_mid * math.cos(a0), cy + r_mid * math.sin(a0))
            p_b = (cx + r_mid * math.cos(a1), cy + r_mid * math.sin(a1))
            arc_str += make_strut(p_a, p_b, belt_t, belt_h, "USE BeltRubber", indent)
        return arc_str

    # Motor pulley back wrap: from phi_pos to (phi_neg + 2*pi)
    out += add_arc(x1, y1, r1_mid, phi_pos, phi_neg + 2.0 * math.pi, 8)
    # Shoulder pulley front wrap: from phi_neg to phi_pos
    out += add_arc(x2, y2, r2_mid, phi_neg, phi_pos, 12)

    return (
        f"{indent}Transform {{\n"
        f"{indent}  translation 0 0 {fmt(z)}\n"
        f"{indent}  children [\n"
        f"{out}"
        f"{indent}  ]\n"
        f"{indent}}}\n"
    )


def make_microswitch(x, y, z, rot_str="0 0 1 0", sensor_name=None, indent="          "):
    """
    Create a 12x6x6mm SPDT limit microswitch with silver lever and 3 solder pins.
    If sensor_name is provided, wraps it in a Webots TouchSensor (type "bumper")
    with a matching boundingObject so controllers/firmware can read contact state.
    """
    node_type = "TouchSensor" if sensor_name else "Transform"
    extra_fields = (
        f'{indent}  name "{sensor_name}"\n'
        f'{indent}  type "bumper"\n'
        if sensor_name
        else ""
    )
    bounding_str = (
        f"{indent}  boundingObject Transform {{\n"
        f"{indent}    translation 0 0 0.001\n"
        f"{indent}    children [ Box {{ size 0.014 0.008 0.007 }} ]\n"
        f"{indent}  }}\n"
        if sensor_name
        else ""
    )
    return (
        f"{indent}{node_type} {{\n"
        f"{indent}  translation {fmt(x)} {fmt(y)} {fmt(z)}\n"
        f"{indent}  rotation {rot_str}\n"
        f"{extra_fields}"
        f"{indent}  children [\n"
        f"{indent}    Shape {{ appearance USE BlackPLA geometry Box {{ size 0.012 0.0055 0.006 }} }}\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0.003 0 0.0033\n"
        f"{indent}      children [ Shape {{ appearance USE ConnectorWhite geometry Cylinder {{ height 0.0012 radius 0.0009 }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0.0005 0 0.0044\n"
        f"{indent}      rotation 0 1 0 -0.22\n"
        f"{indent}      children [ Shape {{ appearance USE AluminumSilver geometry Box {{ size 0.012 0.0038 0.0006 }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    Transform {{ translation -0.004 0 -0.0045 children [ Shape {{ appearance USE AluminumSilver geometry Box {{ size 0.0009 0.0016 0.003 }} }} ] }}\n"
        f"{indent}    Transform {{ translation  0.000 0 -0.0045 children [ Shape {{ appearance USE AluminumSilver geometry Box {{ size 0.0009 0.0016 0.003 }} }} ] }}\n"
        f"{indent}    Transform {{ translation  0.004 0 -0.0045 children [ Shape {{ appearance USE AluminumSilver geometry Box {{ size 0.0009 0.0016 0.003 }} }} ] }}\n"
        f"{indent}  ]\n"
        f"{bounding_str}"
        f"{indent}}}\n"
    )


def make_top_electronics(pcb_l, pcb_w, pcb_t, pcb_z, indent="          "):
    """
    Create the top perfboard with modularly socketed ESP32-WROOM-32 DevKit V4
    and red CNC Shield V3 (2x2 A4988 driver grid with 5-fin heatsinks,
    yellow/red sockets, blue terminal block, jumper blocks, endstop headers).
    """
    top_z = pcb_t * 0.5

    # Corner M3 mounting screws on top of perfboard
    screws_str = ""
    for sx_sign in (-1, 1):
        for sy_sign in (-1, 1):
            st_x = sx_sign * (pcb_l * 0.36)
            st_y = sy_sign * (pcb_w * 0.34)
            screws_str += (
                f"{indent}    Transform {{\n"
                f"{indent}      translation {fmt(st_x)} {fmt(st_y)} {fmt(top_z + 0.0012)}\n"
                f"{indent}      children [ Shape {{ appearance USE ChromeSteel geometry Cylinder {{ height 0.0024 radius 0.0024 }} }} ]\n"
                f"{indent}    }}\n"
            )

    # Subtle copper perfboard pad rows
    perf_pads_str = ""
    for row_i in range(-4, 5):
        py = row_i * 0.009
        perf_pads_str += (
            f"{indent}    Transform {{\n"
            f"{indent}      translation 0 {fmt(py)} {fmt(top_z + 0.00015)}\n"
            f"{indent}      children [ Shape {{ appearance USE BrassNut geometry Box {{ size {fmt(pcb_l * 0.86)} 0.0012 0.0003 }} }} ]\n"
            f"{indent}    }}\n"
        )

    # ESP32 dual rows of 19 silver pin/solder dots along x = +-0.012
    esp_pins_str = ""
    for p_idx in range(19):
        py = -0.0225 + p_idx * 0.0025
        for px in (-0.012, 0.012):
            esp_pins_str += (
                f"{indent}            Transform {{\n"
                f"{indent}              translation {fmt(px)} {fmt(py)} 0.0009\n"
                f"{indent}              children [ Shape {{ appearance USE AluminumSilver geometry Cylinder {{ height 0.0006 radius 0.0007 }} }} ]\n"
                f"{indent}            }}\n"
            )

    # 2x2 grid of 4 stepper driver slots on CNC Shield V3 (3 yellow sockets + 1 red socket)
    driver_slots = [
        (-0.011,  0.011, "USE YellowPLA"),  # X
        ( 0.011,  0.011, "USE YellowPLA"),  # Y
        (-0.011, -0.011, "USE YellowPLA"),  # Z
        ( 0.011, -0.011, "USE PcbRed"),     # A
    ]
    drivers_str = ""
    for idx, (dx_drv, dy_drv, sock_app) in enumerate(driver_slots):
        # 5-fin silver aluminum heatsink
        fins_str = ""
        for f_i in range(-2, 3):
            fy = f_i * 0.0019
            fins_str += (
                f"{indent}              Transform {{\n"
                f"{indent}                translation 0 {fmt(fy)} 0.0028\n"
                f"{indent}                children [ Shape {{ appearance USE AluminumSilver geometry Box {{ size 0.009 0.0008 0.0046 }} }} ]\n"
                f"{indent}              }}\n"
            )

        drivers_str += (
            f"{indent}        # Stepper driver {idx + 1} (socket + internal cap + red A4988 PCB + 5-fin heatsink)\n"
            f"{indent}        Transform {{\n"
            f"{indent}          translation {fmt(dx_drv)} {fmt(dy_drv)} 0.0008\n"
            f"{indent}          children [\n"
            f"{indent}            # Two colored female socket rails (yellow or red)\n"
            f"{indent}            Transform {{\n"
            f"{indent}              translation -0.0068 0 0.0038\n"
            f"{indent}              children [ Shape {{ appearance {sock_app} geometry Box {{ size 0.0026 0.020 0.0075 }} }} ]\n"
            f"{indent}            }}\n"
            f"{indent}            Transform {{\n"
            f"{indent}              translation 0.0068 0 0.0038\n"
            f"{indent}              children [ Shape {{ appearance {sock_app} geometry Box {{ size 0.0026 0.020 0.0075 }} }} ]\n"
            f"{indent}            }}\n"
            f"{indent}            # Electrolytic capacitor tucked inside socket\n"
            f"{indent}            Transform {{\n"
            f"{indent}              translation 0 0 0.0035\n"
            f"{indent}              children [\n"
            f"{indent}                Shape {{ appearance USE DarkSteel geometry Cylinder {{ height 0.0065 radius 0.0032 }} }}\n"
            f"{indent}                Transform {{\n"
            f"{indent}                  translation 0 0 0.0034\n"
            f"{indent}                  children [ Shape {{ appearance USE AluminumSilver geometry Cylinder {{ height 0.0004 radius 0.0028 }} }} ]\n"
            f"{indent}                }}\n"
            f"{indent}              ]\n"
            f"{indent}            }}\n"
            f"{indent}            # Red A4988 driver carrier PCB\n"
            f"{indent}            Transform {{\n"
            f"{indent}              translation 0 0 0.0083\n"
            f"{indent}              children [\n"
            f"{indent}                Shape {{ appearance USE PcbRed geometry Box {{ size 0.015 0.020 0.0016 }} }}\n"
            f"{indent}                # Silver heatsink base plate\n"
            f"{indent}                Transform {{\n"
            f"{indent}                  translation 0 0.002 0.0014\n"
            f"{indent}                  children [ Shape {{ appearance USE AluminumSilver geometry Box {{ size 0.009 0.009 0.0012 }} }} ]\n"
            f"{indent}                }}\n"
            f"{fins_str}"
            f"{indent}                # Silver current-limit trimpot\n"
            f"{indent}                Transform {{\n"
            f"{indent}                  translation 0 -0.0065 0.0016\n"
            f"{indent}                  children [ Shape {{ appearance USE AluminumSilver geometry Cylinder {{ height 0.0016 radius 0.0018 }} }} ]\n"
            f"{indent}                }}\n"
            f"{indent}              ]\n"
            f"{indent}            }}\n"
            f"{indent}          ]\n"
            f"{indent}        }}\n"
        )

    # 4 modular jumper wires bridging ESP32 to CNC Shield
    jumpers_str = ""
    jumper_colors = ["USE ElectronicsBlue", "USE PcbRed", "USE YellowPLA", "USE BlackPLA"]
    for j_idx, j_app in enumerate(jumper_colors):
        jy = -0.012 + j_idx * 0.008
        jumpers_str += (
            f"{indent}    Transform {{\n"
            f"{indent}      translation 0.017 {fmt(jy)} {fmt(top_z + 0.004)}\n"
            f"{indent}      children [ Shape {{ appearance {j_app} geometry Box {{ size 0.012 0.0016 0.0016 }} }} ]\n"
            f"{indent}    }}\n"
        )

    return (
        f"{indent}Transform {{\n"
        f"{indent}  translation 0 0 {fmt(pcb_z)}\n"
        f"{indent}  children [\n"
        f"{indent}    # Dark spacer mounting plate underneath perfboard\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0 0 {fmt(-pcb_t * 0.5 - 0.0035)}\n"
        f"{indent}      children [ Shape {{ appearance USE DarkSteel geometry Box {{ size {fmt(pcb_l * 0.96)} {fmt(pcb_w * 0.92)} 0.003 }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    # 3 white 3-pin JST-XH limit/servo connectors on front edge\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0.032 {fmt(-pcb_w * 0.44)} {fmt(top_z + 0.0035)}\n"
        f"{indent}      children [ Shape {{ appearance USE ConnectorWhite geometry Box {{ size 0.009 0.006 0.007 }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0.043 {fmt(-pcb_w * 0.44)} {fmt(top_z + 0.0035)}\n"
        f"{indent}      children [ Shape {{ appearance USE ConnectorWhite geometry Box {{ size 0.009 0.006 0.007 }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0.054 {fmt(-pcb_w * 0.44)} {fmt(top_z + 0.0035)}\n"
        f"{indent}      children [ Shape {{ appearance USE ConnectorWhite geometry Box {{ size 0.009 0.006 0.007 }} }} ]\n"
        f"{indent}    }}\n"
        f"{indent}    # Perfboard base (فیبر سوراخ‌دار)\n"
        f"{indent}    Shape {{\n"
        f"{indent}      appearance USE PcbBoard\n"
        f"{indent}      geometry Box {{ size {fmt(pcb_l)} {fmt(pcb_w)} {fmt(pcb_t)} }}\n"
        f"{indent}    }}\n"
        f"{perf_pads_str}"
        f"{screws_str}"
        f"{jumpers_str}"
        f"{indent}    # ================================================================\n"
        f"{indent}    # MODULAR ESP32-WROOM-32 DevKit V4 (+X side, socketed on headers)\n"
        f"{indent}    # ================================================================\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation 0.036 0 {fmt(top_z)}\n"
        f"{indent}      children [\n"
        f"{indent}        # Two parallel black female pin-header socket rails\n"
        f"{indent}        Transform {{\n"
        f"{indent}          translation -0.012 0 0.003\n"
        f"{indent}          children [ Shape {{ appearance USE BlackPLA geometry Box {{ size 0.0026 0.048 0.006 }} }} ]\n"
        f"{indent}        }}\n"
        f"{indent}        Transform {{\n"
        f"{indent}          translation 0.012 0 0.003\n"
        f"{indent}          children [ Shape {{ appearance USE BlackPLA geometry Box {{ size 0.0026 0.048 0.006 }} }} ]\n"
        f"{indent}        }}\n"
        f"{indent}        # ESP32 DevKit V4 black PCB (28 x 55 mm)\n"
        f"{indent}        Transform {{\n"
        f"{indent}          translation 0 0 0.0068\n"
        f"{indent}          children [\n"
        f"{indent}            Shape {{ appearance USE BlackPLA geometry Box {{ size 0.028 0.055 0.0016 }} }}\n"
        f"{esp_pins_str}"
        f"{indent}            # Silver ESP-WROOM-32 RF shield can (leaving PCB antenna at +Y tip)\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation 0 0.011 0.0023\n"
        f"{indent}              children [ Shape {{ appearance USE AluminumSilver geometry Box {{ size 0.016 0.018 0.003 }} }} ]\n"
        f"{indent}            }}\n"
        f"{indent}            # Yellow-tan tantalum capacitor\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation -0.002 -0.003 0.0017\n"
        f"{indent}              children [ Shape {{ appearance USE YellowPLA geometry Box {{ size 0.0035 0.0025 0.0018 }} }} ]\n"
        f"{indent}            }}\n"
        f"{indent}            # AMS1117 voltage regulator\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation 0.004 -0.005 0.0016\n"
        f"{indent}              children [ Shape {{ appearance USE DarkSteel geometry Box {{ size 0.004 0.0065 0.0016 }} }} ]\n"
        f"{indent}            }}\n"
        f"{indent}            # CP2102 USB-UART IC\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation -0.002 -0.012 0.0013\n"
        f"{indent}              children [ Shape {{ appearance USE DarkSteel geometry Box {{ size 0.005 0.005 0.0010 }} }} ]\n"
        f"{indent}            }}\n"
        f"{indent}            # Silver USB-C port at -Y edge\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation 0 -0.0245 0.0024\n"
        f"{indent}              children [\n"
        f"{indent}                Shape {{ appearance USE AluminumSilver geometry Box {{ size 0.009 0.007 0.0032 }} }}\n"
        f"{indent}                Transform {{\n"
        f"{indent}                  translation 0 -0.0034 0\n"
        f"{indent}                  children [ Shape {{ appearance USE DarkSteel geometry Box {{ size 0.0065 0.0005 0.0018 }} }} ]\n"
        f"{indent}                }}\n"
        f"{indent}              ]\n"
        f"{indent}            }}\n"
        f"{indent}            # EN & BOOT tactile buttons (silver housing + black circular cap)\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation -0.0075 -0.022 0.0016\n"
        f"{indent}              children [\n"
        f"{indent}                Shape {{ appearance USE AluminumSilver geometry Box {{ size 0.0035 0.0045 0.0016 }} }}\n"
        f"{indent}                Transform {{ translation 0 0 0.0010 children [ Shape {{ appearance USE BlackPLA geometry Cylinder {{ height 0.0008 radius 0.0011 }} }} ] }}\n"
        f"{indent}              ]\n"
        f"{indent}            }}\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation 0.0075 -0.022 0.0016\n"
        f"{indent}              children [\n"
        f"{indent}                Shape {{ appearance USE AluminumSilver geometry Box {{ size 0.0035 0.0045 0.0016 }} }}\n"
        f"{indent}                Transform {{ translation 0 0 0.0010 children [ Shape {{ appearance USE BlackPLA geometry Cylinder {{ height 0.0008 radius 0.0011 }} }} ] }}\n"
        f"{indent}              ]\n"
        f"{indent}            }}\n"
        f"{indent}            # Red power LED\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation -0.006 -0.015 0.0012\n"
        f"{indent}              children [ Shape {{ appearance USE LedRed geometry Box {{ size 0.002 0.0014 0.001 }} }} ]\n"
        f"{indent}            }}\n"
        f"{indent}          ]\n"
        f"{indent}        }}\n"
        f"{indent}      ]\n"
        f"{indent}    }}\n"
        f"{indent}    # ================================================================\n"
        f"{indent}    # MODULAR CNC SHIELD V3 (-X side, red PCB socketed on perfboard)\n"
        f"{indent}    # ================================================================\n"
        f"{indent}    Transform {{\n"
        f"{indent}      translation -0.022 0 {fmt(top_z)}\n"
        f"{indent}      children [\n"
        f"{indent}        # Modular female header mounting rails underneath shield\n"
        f"{indent}        Transform {{\n"
        f"{indent}          translation 0 0.023 0.0025\n"
        f"{indent}          children [ Shape {{ appearance USE BlackPLA geometry Box {{ size 0.052 0.0026 0.005 }} }} ]\n"
        f"{indent}        }}\n"
        f"{indent}        Transform {{\n"
        f"{indent}          translation 0 -0.023 0.0025\n"
        f"{indent}          children [ Shape {{ appearance USE BlackPLA geometry Box {{ size 0.052 0.0026 0.005 }} }} ]\n"
        f"{indent}        }}\n"
        f"{indent}        # Iconic red CNC Shield V3 PCB (68 x 53 mm)\n"
        f"{indent}        Transform {{\n"
        f"{indent}          translation 0 0 0.0058\n"
        f"{indent}          children [\n"
        f"{indent}            Shape {{ appearance USE PcbRed geometry Box {{ size 0.068 0.053 0.0016 }} }}\n"
        f"{drivers_str}"
        f"{indent}            # Blue 2-pin 12V power screw terminal block\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation -0.028 -0.017 0.0058\n"
        f"{indent}              children [\n"
        f"{indent}                Shape {{ appearance USE ElectronicsBlue geometry Box {{ size 0.009 0.012 0.010 }} }}\n"
        f"{indent}                Transform {{\n"
        f"{indent}                  translation 0 0.003 0.0052\n"
        f"{indent}                  children [ Shape {{ appearance USE ChromeSteel geometry Cylinder {{ height 0.001 radius 0.0018 }} }} ]\n"
        f"{indent}                }}\n"
        f"{indent}                Transform {{\n"
        f"{indent}                  translation 0 -0.003 0.0052\n"
        f"{indent}                  children [ Shape {{ appearance USE ChromeSteel geometry Cylinder {{ height 0.001 radius 0.0018 }} }} ]\n"
        f"{indent}                }}\n"
        f"{indent}              ]\n"
        f"{indent}            }}\n"
        f"{indent}            # Blue & yellow jumper/config header blocks\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation 0.026 0.015 0.004\n"
        f"{indent}              children [ Shape {{ appearance USE ElectronicsBlue geometry Box {{ size 0.006 0.010 0.006 }} }} ]\n"
        f"{indent}            }}\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation 0.026 0.005 0.004\n"
        f"{indent}              children [ Shape {{ appearance USE YellowPLA geometry Box {{ size 0.006 0.008 0.006 }} }} ]\n"
        f"{indent}            }}\n"
        f"{indent}            # Long black endstop & control pin-header strip along +X edge\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation 0.029 -0.012 0.004\n"
        f"{indent}              children [ Shape {{ appearance USE BlackPLA geometry Box {{ size 0.004 0.022 0.006 }} }} ]\n"
        f"{indent}            }}\n"
        f"{indent}            # Reset (RST) tactile button in corner\n"
        f"{indent}            Transform {{\n"
        f"{indent}              translation -0.028 0.018 0.0024\n"
        f"{indent}              children [\n"
        f"{indent}                Shape {{ appearance USE AluminumSilver geometry Box {{ size 0.0055 0.0055 0.0030 }} }}\n"
        f"{indent}                Transform {{ translation 0 0 0.0018 children [ Shape {{ appearance USE BlackPLA geometry Cylinder {{ height 0.0010 radius 0.0015 }} }} ] }}\n"
        f"{indent}              ]\n"
        f"{indent}            }}\n"
        f"{indent}          ]\n"
        f"{indent}        }}\n"
        f"{indent}      ]\n"
        f"{indent}    }}\n"
        f"{indent}  ]\n"
        f"{indent}}}\n"
    )


def generate_proto(dims):
    t = dims["tower"]
    zc = dims["z_carriage"]
    arms = dims["arms"]
    wg = dims["wrist_gripper"]

    tower_h = mm(t["tower_height_mm"])
    rod_r_circle = mm(t["rod_circle_radius_mm"])
    rod_r = mm(t["rod_diameter_mm"]) * 0.5
    lead_r = mm(t["leadscrew_diameter_mm"]) * 0.5
    base_h = mm(t["base_height_mm"])
    base_r = mm(t["base_radius_mm"])
    motor_mount_z = mm(t["motor_mount_z_mm"])
    motor_mount_t = mm(t["motor_mount_thickness_mm"])
    coupler_r = mm(t["coupler_diameter_mm"]) * 0.5
    coupler_h = mm(t["coupler_height_mm"])
    top_t = mm(t["top_plate_thickness_mm"])
    pcb_l = mm(t["pcb_length_mm"])
    pcb_w = mm(t["pcb_width_mm"])
    pcb_t = mm(t["pcb_thickness_mm"])

    z_init = mm(zc["z_initial_mm"])
    z_min = mm(zc["z_min_mm"])
    z_max = mm(zc["z_max_mm"])
    carriage_t = mm(zc["carriage_thickness_mm"])
    shoulder_x = mm(zc["shoulder_offset_x_mm"])

    L1 = mm(arms["L1_mm"])
    L2 = mm(arms["L2_mm"])
    l1_w = mm(arms["link1_width_mm"])
    l1_t = mm(arms["link1_thickness_mm"])
    l2_w = mm(arms["link2_width_mm"])
    l2_t = mm(arms["link2_thickness_mm"])
    pulley_r = mm(arms["pulley_diameter_mm"]) * 0.5
    pulley_h = mm(arms["pulley_height_mm"])
    motor_pulley_r = mm(arms["motor_pulley_diameter_mm"]) * 0.5
    belt_h = mm(arms["belt_height_mm"])
    belt_t = mm(arms["belt_thickness_mm"])

    wrist_x = mm(wg["wrist_offset_x_mm"])
    jaw_len = mm(wg["gripper_jaw_length_mm"])
    jaw_thick = mm(wg["gripper_jaw_thickness_mm"])
    gear_r = mm(wg["gripper_gear_diameter_mm"]) * 0.5
    pivot_spacing = mm(wg["gripper_pivot_spacing_mm"])

    # Rod coordinates: 1 front rod (0 deg, under shoulder) and 2 rear rods (+120, -120 deg)
    rod_angles_deg = [0.0, 120.0, -120.0]
    rod_pts = [
        (rod_r_circle * math.cos(math.radians(a)), rod_r_circle * math.sin(math.radians(a)))
        for a in rod_angles_deg
    ]

    # Tower vertical rods span from base_h*0.4 up to tower_h
    rod_len = tower_h - base_h * 0.4
    rod_center_z = base_h * 0.4 + rod_len * 0.5

    # Z-axis NEMA-17 sits directly on the circular base (bottom at 4mm, top at 44mm)
    base_motor_z = 0.024
    # Flexible aluminum coupler sits below the middle triangular brace plate
    coupler_bottom_z = 0.048
    coupler_top_z = coupler_bottom_z + coupler_h
    lead_start_z = coupler_top_z - 0.010  # clamped 10mm inside top of coupler
    lead_top_z = tower_h - top_t * 0.15
    lead_len = lead_top_z - lead_start_z
    lead_center_z = lead_start_z + lead_len * 0.5

    # PCB sits on 14mm standoffs above top plate
    pcb_z = tower_h + 0.014 + pcb_t * 0.5

    # Helper to build triangular frame struts & rod bosses at a given z
    def build_tri_plate(z_pos, thickness, include_center_hub=False, indent="        "):
        out = f"{indent}Transform {{\n{indent}  translation 0 0 {fmt(z_pos)}\n{indent}  children [\n"
        for rx, ry in rod_pts:
            out += (
                f"{indent}    Transform {{\n"
                f"{indent}      translation {fmt(rx)} {fmt(ry)} 0\n"
                f"{indent}      children [\n"
                f"{indent}        Shape {{\n"
                f"{indent}          appearance USE YellowPLA\n"
                f"{indent}          geometry Cylinder {{ height {fmt(thickness)} radius {fmt(rod_r * 2.5)} }}\n"
                f"{indent}        }}\n"
                f"{indent}      ]\n"
                f"{indent}    }}\n"
            )
        # Connect the 3 rod bosses in a triangle
        for i in range(3):
            out += make_strut(rod_pts[i], rod_pts[(i + 1) % 3], 0.016, thickness, "USE YellowPLA", indent + "    ")
        if include_center_hub:
            out += (
                f"{indent}    Shape {{\n"
                f"{indent}      appearance USE YellowPLA\n"
                f"{indent}      geometry Cylinder {{ height {fmt(thickness)} radius 0.018 }}\n"
                f"{indent}    }}\n"
            )
            for rx, ry in rod_pts:
                out += make_strut((0.0, 0.0), (rx, ry), 0.014, thickness, "USE YellowPLA", indent + "    ")
        out += f"{indent}  ]\n{indent}}}\n"
        return out

    # Smooth rods & bearing collars
    rods_str = ""
    carriage_bearings_str = ""
    for rx, ry in rod_pts:
        rods_str += (
            f"        Transform {{\n"
            f"          translation {fmt(rx)} {fmt(ry)} {fmt(rod_center_z)}\n"
            f"          children [\n"
            f"            Shape {{\n"
            f"              appearance USE ChromeSteel\n"
            f"              geometry Cylinder {{ height {fmt(rod_len)} radius {fmt(rod_r)} }}\n"
            f"            }}\n"
            f"          ]\n"
            f"        }}\n"
        )
        carriage_bearings_str += (
            f"            Transform {{\n"
            f"              translation {fmt(rx)} {fmt(ry)} 0\n"
            f"              children [\n"
            f"                Shape {{\n"
            f"                  appearance USE AluminumSilver\n"
            f"                  geometry Cylinder {{ height {fmt(carriage_t + 0.008)} radius {fmt(rod_r * 1.9)} }}\n"
            f"                }}\n"
            f"              ]\n"
            f"            }}\n"
        )

    # Top PCB standoffs
    standoffs_str = ""
    for sx_sign in (-1, 1):
        for sy_sign in (-1, 1):
            st_x = sx_sign * (pcb_l * 0.36)
            st_y = sy_sign * (pcb_w * 0.34)
            standoffs_str += (
                f"        Transform {{\n"
                f"          translation {fmt(st_x)} {fmt(st_y)} {fmt(tower_h + 0.007)}\n"
                f"          children [\n"
                f"            Shape {{\n"
                f"              appearance USE AluminumSilver\n"
                f"              geometry Cylinder {{ height 0.014 radius 0.0025 }}\n"
                f"            }}\n"
                f"          ]\n"
                f"        }}\n"
            )

    # Circular yellow base with 3 tall cylindrical rod clamp bosses + 3 mounting lugs
    open_base_str = (
        f"          Transform {{\n"
        f"            translation 0 0 0.005\n"
        f"            children [\n"
        f"              Shape {{\n"
        f"                appearance USE YellowPLA\n"
        f"                geometry Cylinder {{ height 0.010 radius {fmt(base_r)} subdivision 32 }}\n"
        f"              }}\n"
        f"            ]\n"
        f"          }}\n"
        f"          Transform {{\n"
        f"            translation 0 0 {fmt(base_h * 0.5)}\n"
        f"            children [\n"
    )
    for idx, (rx, ry) in enumerate(rod_pts):
        ang_rad = math.radians(rod_angles_deg[idx])
        lug_x = (base_r + 0.006) * math.cos(ang_rad + 0.55)
        lug_y = (base_r + 0.006) * math.sin(ang_rad + 0.55)
        open_base_str += (
            f"              Transform {{\n"
            f"                translation {fmt(rx)} {fmt(ry)} 0.005\n"
            f"                children [\n"
            f"                  Shape {{\n"
            f"                    appearance USE YellowPLA\n"
            f"                    geometry Cylinder {{ height {fmt(base_h + 0.010)} radius 0.014 }}\n"
            f"                  }}\n"
            f"                ]\n"
            f"              }}\n"
            f"              Transform {{\n"
            f"                translation {fmt(lug_x)} {fmt(lug_y)} {fmt(-base_h * 0.5 + 0.005)}\n"
            f"                children [\n"
            f"                  Shape {{\n"
            f"                    appearance USE YellowPLA\n"
            f"                    geometry Cylinder {{ height 0.010 radius 0.009 }}\n"
            f"                  }}\n"
            f"                  Transform {{\n"
            f"                    translation 0 0 0.0052\n"
            f"                    children [ Shape {{ appearance USE DarkSteel geometry Cylinder {{ height 0.001 radius 0.0022 }} }} ]\n"
            f"                  }}\n"
            f"                ]\n"
            f"              }}\n"
        )
    for i in range(3):
        open_base_str += make_strut(rod_pts[i], rod_pts[(i + 1) % 3], 0.016, base_h, "USE YellowPLA", "              ")
    open_base_str += "            ]\n          }\n"

    # Middle triangular brace plate above flexible coupler with 608ZZ guide bearing & Z-axis microswitch
    motor_mount_plate_str = build_tri_plate(motor_mount_z, motor_mount_t, include_center_hub=True, indent="          ")
    motor_mount_plate_str += (
        f"          # 608ZZ guide bearing in middle triangular brace plate\n"
        f"          Transform {{\n"
        f"            translation 0 0 {fmt(motor_mount_z)}\n"
        f"            children [\n"
        f"              Shape {{ appearance USE AluminumSilver geometry Cylinder {{ height 0.007 radius 0.011 }} }}\n"
        f"              Shape {{ appearance USE DarkSteel geometry Cylinder {{ height 0.0074 radius 0.0085 }} }}\n"
        f"            ]\n"
        f"          }}\n"
        f"          # Z-axis Homing Microswitch visual + static bumper target on rear edge of middle plate\n"
        f"          Transform {{\n"
        f"            translation -0.035 -0.023 {fmt(motor_mount_z)}\n"
        f"            children [ Shape {{ appearance USE YellowPLA geometry Box {{ size 0.014 0.014 {fmt(motor_mount_t)} }} }} ]\n"
        f"          }}\n"
        f"          Solid {{\n"
        f"            translation -0.036 -0.023 {fmt(motor_mount_z + motor_mount_t * 0.5 + 0.0025)}\n"
        f"            rotation 0 0 1 3.141593\n"
        f"            name \"z_limit_switch_body\"\n"
        f"            children [\n"
        f"{make_microswitch(0.0, 0.0, 0.0, rot_str='0 0 1 0', sensor_name=None, indent='              ')}"
        f"            ]\n"
        f"            boundingObject Transform {{\n"
        f"              translation 0 0 0.001\n"
        f"              children [ Box {{ size 0.014 0.008 0.007 }} ]\n"
        f"            }}\n"
        f"          }}\n"
    )

    # Detailed aluminum flexible spiral shaft coupler
    collar_h = 0.007
    flex_h = max(0.008, coupler_h - 2.0 * collar_h)
    bot_collar_z = coupler_bottom_z + collar_h * 0.5
    top_collar_z = coupler_top_z - collar_h * 0.5
    flex_start_z = coupler_bottom_z + collar_h
    coupler_str = (
        f"          # Aluminum flexible spiral shaft coupler\n"
        f"          Transform {{\n"
        f"            translation 0 0 {fmt(bot_collar_z)}\n"
        f"            children [\n"
        f"              Shape {{\n"
        f"                appearance USE AluminumSilver\n"
        f"                geometry Cylinder {{ height {fmt(collar_h)} radius {fmt(coupler_r)} }}\n"
        f"              }}\n"
        f"              Transform {{\n"
        f"                translation 0 {fmt(coupler_r)} 0\n"
        f"                rotation 1 0 0 1.570796\n"
        f"                children [ Shape {{ appearance USE DarkSteel geometry Cylinder {{ height 0.003 radius 0.0018 }} }} ]\n"
        f"              }}\n"
        f"            ]\n"
        f"          }}\n"
        f"          Transform {{\n"
        f"            translation 0 0 {fmt(top_collar_z)}\n"
        f"            children [\n"
        f"              Shape {{\n"
        f"                appearance USE AluminumSilver\n"
        f"                geometry Cylinder {{ height {fmt(collar_h)} radius {fmt(coupler_r)} }}\n"
        f"              }}\n"
        f"              Transform {{\n"
        f"                translation 0 {fmt(-coupler_r)} 0\n"
        f"                rotation 1 0 0 1.570796\n"
        f"                children [ Shape {{ appearance USE DarkSteel geometry Cylinder {{ height 0.003 radius 0.0018 }} }} ]\n"
        f"              }}\n"
        f"            ]\n"
        f"          }}\n"
    )
    # Alternating bright rings & dark spiral grooves in middle section
    num_grooves = 4
    step_f = flex_h / float(num_grooves)
    for g in range(num_grooves):
        gz = flex_start_z + (g + 0.5) * step_f
        coupler_str += (
            f"          Transform {{\n"
            f"            translation 0 0 {fmt(gz)}\n"
            f"            children [\n"
            f"              Shape {{\n"
            f"                appearance USE DarkSteel\n"
            f"                geometry Cylinder {{ height {fmt(step_f * 0.48)} radius {fmt(coupler_r * 0.80)} }}\n"
            f"              }}\n"
            f"            ]\n"
            f"          }}\n"
        )
        if g < num_grooves - 1:
            rz = flex_start_z + (g + 1.0) * step_f
            coupler_str += (
                f"          Transform {{\n"
                f"            translation 0 0 {fmt(rz)}\n"
                f"            children [\n"
                f"              Shape {{\n"
                f"                appearance USE AluminumSilver\n"
                f"                geometry Cylinder {{ height {fmt(step_f * 0.52)} radius {fmt(coupler_r)} }}\n"
                f"              }}\n"
                f"            ]\n"
                f"          }}\n"
            )

    # Visibly threaded T8 leadscrew + 608ZZ top bearing
    leadscrew_str = (
        f"          # Central T8 threaded leadscrew core\n"
        f"          Transform {{\n"
        f"            translation 0 0 {fmt(lead_center_z)}\n"
        f"            children [\n"
        f"              Shape {{\n"
        f"                appearance USE StepperBody\n"
        f"                geometry Cylinder {{ height {fmt(lead_len)} radius {fmt(lead_r * 0.80)} }}\n"
        f"              }}\n"
        f"            ]\n"
        f"          }}\n"
    )
    thread_z = coupler_top_z + 0.002
    thread_pitch = 0.0028
    thread_end_z = tower_h - top_t - 0.002
    while thread_z < thread_end_z:
        leadscrew_str += (
            f"          Transform {{\n"
            f"            translation 0 0 {fmt(thread_z)}\n"
            f"            children [\n"
            f"              Shape {{\n"
            f"                appearance USE ChromeSteel\n"
            f"                geometry Cylinder {{ height 0.0012 radius {fmt(lead_r)} subdivision 12 }}\n"
            f"              }}\n"
            f"            ]\n"
            f"          }}\n"
        )
        thread_z += thread_pitch

    # 608ZZ bearing in top plate
    leadscrew_str += (
        f"          # 608ZZ leadscrew top bearing\n"
        f"          Transform {{\n"
        f"            translation 0 0 {fmt(tower_h - top_t * 0.5)}\n"
        f"            children [\n"
        f"              Shape {{\n"
        f"                appearance USE AluminumSilver\n"
        f"                geometry Cylinder {{ height 0.007 radius 0.011 }}\n"
        f"              }}\n"
        f"              Shape {{\n"
        f"                appearance USE DarkSteel\n"
        f"                geometry Cylinder {{ height 0.0074 radius 0.0085 }}\n"
        f"              }}\n"
        f"              Shape {{\n"
        f"                appearance USE ChromeSteel\n"
        f"                geometry Cylinder {{ height 0.0078 radius 0.005 }}\n"
        f"              }}\n"
        f"            ]\n"
        f"          }}\n"
    )

    # Two upper NEMA-17 motors mounted underneath rear Z-carriage shelf at (-56mm, +-23mm)
    # Motor shafts extend upward through carriage; GT2 pulleys sit above carriage
    m_x = -0.056
    m_y = 0.023
    m_z = -carriage_t * 0.5 - 0.020
    z_tier1 = carriage_t * 0.5 + 0.008   # Lower tier (Y-axis)
    z_tier2 = z_tier1 + 0.0115           # Upper tier (X-axis)

    # Link 1 anchor sits at z_tier1 so lower tier is at z=0 and upper tier is at z=+0.015 in Link 1 frame
    link1_z_rel = z_tier1
    tier_offset = z_tier2 - z_tier1
    tier3_z = tier_offset * 2.0
    # Link 2 anchor sits at the center of Elbow Tier 2 (L1, 0, tier3_z)
    link2_z_rel = tier3_z

    # Motor mounting ears & 4 M3 bolts on top of carriage for each of the 2 upper motors
    carriage_motor_mounts_str = ""
    for sy_sign in (1.0, -1.0):
        cy_m = sy_sign * m_y
        carriage_motor_mounts_str += (
            f"            Transform {{\n"
            f"              translation {fmt(m_x)} {fmt(cy_m)} 0\n"
            f"              children [\n"
            f"                Shape {{\n"
            f"                  appearance USE YellowPLA\n"
            f"                  geometry Box {{ size 0.046 0.046 {fmt(carriage_t)} }}\n"
            f"                }}\n"
            f"              ]\n"
            f"            }}\n"
        )
        for bx in (-0.0155, 0.0155):
            for by in (-0.0155, 0.0155):
                carriage_motor_mounts_str += (
                    f"            Transform {{\n"
                    f"              translation {fmt(m_x + bx)} {fmt(cy_m + by)} {fmt(carriage_t * 0.5 + 0.0014)}\n"
                    f"              children [\n"
                    f"                Shape {{\n"
                    f"                  appearance USE DarkSteel\n"
                    f"                  geometry Cylinder {{ height 0.0028 radius 0.0024 }}\n"
                    f"                }}\n"
                    f"              ]\n"
                    f"            }}\n"
                )

    # Extended 5mm shaft for the upper-tier (left, +Y) motor so its pulley reaches z_tier2
    upper_shaft_ext_len = (z_tier2 + 0.006) - (m_z + 0.042)
    upper_shaft_ext_z = (m_z + 0.042) + upper_shaft_ext_len * 0.5
    upper_shaft_ext_str = (
        f"            Transform {{\n"
        f"              translation {fmt(m_x)} {fmt(m_y)} {fmt(upper_shaft_ext_z)}\n"
        f"              children [\n"
        f"                Shape {{\n"
        f"                  appearance USE ChromeSteel\n"
        f"                  geometry Cylinder {{ height {fmt(upper_shaft_ext_len)} radius 0.0025 }}\n"
        f"                }}\n"
        f"              ]\n"
        f"            }}\n"
    )

    # Closed-loop GT2 toothed timing belts
    # Belt 1 (lower tier, Y-axis): right motor (-0.024, -0.034) -> shoulder (shoulder_x, 0) at z_tier1
    belt1_str = make_timing_belt((m_x, -m_y), motor_pulley_r, (shoulder_x, 0.0), pulley_r, z_tier1, belt_h, belt_t, "            ")
    # Belt 2 (upper tier, X-axis): left motor (-0.024, +0.034) -> shoulder (shoulder_x, 0) at z_tier2
    belt2_str = make_timing_belt((m_x, m_y), motor_pulley_r, (shoulder_x, 0.0), pulley_r, z_tier2, belt_h, belt_t, "            ")

    # Coaxial 3-tier black plastic pulley stack in Link 1 frame:
    # Tier 1 (z=0): Y-axis input -> drives Link 1
    # Tier 2 (z=tier_offset): X-axis input from Belt 2
    # Tier 3 (z=tier3_z): coupled rigidly to Tier 2, drives Belt 3 -> Elbow Tier 2
    coaxial_pulleys_str = (
        make_coaxial_pulley_tier(0.0, pulley_r, belt_h, "                  ")
        + make_coaxial_pulley_tier(tier_offset, pulley_r, belt_h, "                  ")
        + (
            f"                  # Coupled black collar joining Tier 2 and Tier 3\n"
            f"                  Transform {{\n"
            f"                    translation 0 0 {fmt(tier_offset * 1.5)}\n"
            f"                    children [\n"
            f"                      Shape {{\n"
            f"                        appearance USE BlackPLA\n"
            f"                        geometry Cylinder {{ height 0.0035 radius {fmt(pulley_r * 0.72)} }}\n"
            f"                      }}\n"
            f"                    ]\n"
            f"                  }}\n"
        )
        + make_coaxial_pulley_tier(tier3_z, pulley_r, belt_h, "                  ")
    )

    # Belt 3 (forearm transmission): Shoulder Tier 3 (0, 0) -> Elbow Tier 2 (L1, 0) at tier3_z
    belt3_str = make_timing_belt((0.0, 0.0), pulley_r, (L1, 0.0), pulley_r, tier3_z, belt_h, belt_t, "                  ")

    # Link 1 visual (origin at shoulder pivot, extends +X by L1)
    # Top surface of Link 1 sits ~2 mm below Belt 3
    l1_mid_x = L1 * 0.5
    l1_beam_z = tier3_z - belt_h * 0.5 - 0.002 - l1_t * 0.5
    # Link 2 visual (origin at elbow pivot, extends +X by L2); beam sits ~2 mm above Belt 3
    l2_mid_x = L2 * 0.5
    l2_beam_z = belt_h * 0.5 + l2_t * 0.5 + 0.002

    # Wrist relative x/z inside Link 2 frame (flush with Servo 1 downward output shaft)
    wrist_rel_x = L2 - 0.002
    wrist_rel_z = l2_beam_z - 0.0065

    # Gripper pivots inside Wrist frame
    grip_pivot_x = 0.024
    grip_pivot_y = pivot_spacing * 0.5
    grip_pivot_z = -0.024

    proto = f"""#VRML_SIM R2025a utf8
# license: Apache License 2.0
# Parametric 3-rod leadscrew SCARA robot with geared 2-finger gripper.

PROTO ScaraRobot [
  field SFVec3f    translation    0 0 0
  field SFRotation rotation       0 0 1 0
  field SFString   name           "scara_robot"
  field SFString   controller     "<none>"
  field MFString   controllerArgs []
  field SFBool     supervisor     FALSE
]
{{
  Robot {{
    translation IS translation
    rotation IS rotation
    name IS name
    controller IS controller
    controllerArgs IS controllerArgs
    supervisor IS supervisor
    selfCollision TRUE
    children [
      # ========================================================================
      # SHARED MATERIALS
      # ========================================================================
      DEF MaterialLibrary Group {{
        children [
          Shape {{
            appearance DEF YellowPLA PBRAppearance {{
              baseColor 0.96 0.80 0.08
              roughness 0.45
              metalness 0.05
            }}
          }}
          Shape {{
            appearance DEF BlackPLA PBRAppearance {{
              baseColor 0.12 0.12 0.14
              roughness 0.55
              metalness 0.08
            }}
          }}
          Shape {{
            appearance DEF ChromeSteel PBRAppearance {{
              baseColor 0.82 0.84 0.87
              roughness 0.18
              metalness 0.92
            }}
          }}
          Shape {{
            appearance DEF StepperBody PBRAppearance {{
              baseColor 0.18 0.19 0.21
              roughness 0.40
              metalness 0.50
            }}
          }}
          Shape {{
            appearance DEF AluminumSilver PBRAppearance {{
              baseColor 0.78 0.80 0.82
              roughness 0.30
              metalness 0.85
            }}
          }}
          Shape {{
            appearance DEF BrassNut PBRAppearance {{
              baseColor 0.82 0.65 0.22
              roughness 0.30
              metalness 0.85
            }}
          }}
          Shape {{
            appearance DEF PcbBoard PBRAppearance {{
              baseColor 0.76 0.60 0.36
              roughness 0.55
              metalness 0.10
            }}
          }}
          Shape {{
            appearance DEF ElectronicsBlue PBRAppearance {{
              baseColor 0.08 0.25 0.55
              roughness 0.40
              metalness 0.15
            }}
          }}
          Shape {{
            appearance DEF BeltRubber PBRAppearance {{
              baseColor 0.08 0.08 0.09
              roughness 0.85
              metalness 0.00
            }}
          }}
          Shape {{
            appearance DEF DarkSteel PBRAppearance {{
              baseColor 0.14 0.15 0.17
              roughness 0.35
              metalness 0.80
            }}
          }}
          Shape {{
            appearance DEF ConnectorWhite PBRAppearance {{
              baseColor 0.92 0.92 0.90
              roughness 0.45
              metalness 0.02
            }}
          }}
          Shape {{
            appearance DEF PcbRed PBRAppearance {{
              baseColor 0.78 0.10 0.10
              roughness 0.40
              metalness 0.12
            }}
          }}
          Shape {{
            appearance DEF LedRed PBRAppearance {{
              baseColor 0.95 0.12 0.12
              emissiveColor 0.60 0.05 0.05
              roughness 0.30
              metalness 0.00
            }}
          }}
          Shape {{
            appearance DEF ServoBlue PBRAppearance {{
              baseColor 0.08 0.35 0.85
              roughness 0.35
              metalness 0.10
            }}
          }}
        ]
      }}

      # ========================================================================
      # STATIC BASE & 3-ROD LEAD-SCREW TOWER
      # ========================================================================
      DEF TowerBase Group {{
        children [
          # Open yellow triangular base frame
{open_base_str}
          # Z-axis NEMA-17 stepper motor mounted under motor plate
{make_nema17(0.0, 0.0, base_motor_z, flip_z=False, indent="          ")}
          # Yellow triangular motor mount plate on top of Z NEMA-17
{motor_mount_plate_str}
          # Detailed aluminum flexible spiral shaft coupler
{coupler_str}
          # Central visibly threaded T8 leadscrew + 608ZZ top bearing
{leadscrew_str}
          # 3 smooth vertical chrome guide rods
{rods_str}
          # Top yellow cap plate
{build_tri_plate(tower_h - top_t * 0.5, top_t, include_center_hub=True, indent="          ")}
          # Top perfboard PCB & modular electronics (ESP32-WROOM-32 DevKit V4 + CNC Shield V3)
{standoffs_str}
{make_top_electronics(pcb_l, pcb_w, pcb_t, pcb_z, indent="          ")}
        ]
      }}

      # ========================================================================
      # Z-AXIS CARRIAGE (SLIDER JOINT)
      # ========================================================================
      SliderJoint {{
        jointParameters JointParameters {{
          axis 0 0 1
          position {fmt(z_init)}
        }}
        device [
          LinearMotor {{
            name "z_motor"
            minPosition {fmt(z_min)}
            maxPosition {fmt(z_max)}
            maxVelocity 0.15
            maxForce 50
          }}
          PositionSensor {{
            name "z_sensor"
          }}
        ]
        endPoint DEF ZCarriage Solid {{
          translation 0 0 {fmt(z_init)}
          name "z_carriage"
          children [
            # Yellow triangular carriage body
{build_tri_plate(0.0, carriage_t, include_center_hub=True, indent="            ")}
            # Central brass flanged T8 leadscrew nut + 4 M3 screws
            Transform {{
              translation 0 0 {fmt(carriage_t * 0.5 + 0.00175)}
              children [
                Shape {{
                  appearance USE BrassNut
                  geometry Cylinder {{ height 0.0035 radius 0.011 }}
                }}
                Transform {{
                  translation 0 0 0.005
                  children [
                    Shape {{
                      appearance USE BrassNut
                      geometry Cylinder {{ height 0.010 radius 0.0051 }}
                    }}
                  ]
                }}
                Transform {{
                  translation 0.008 0 0.0022
                  children [ Shape {{ appearance USE DarkSteel geometry Cylinder {{ height 0.0015 radius 0.0014 }} }} ]
                }}
                Transform {{
                  translation -0.008 0 0.0022
                  children [ Shape {{ appearance USE DarkSteel geometry Cylinder {{ height 0.0015 radius 0.0014 }} }} ]
                }}
                Transform {{
                  translation 0 0.008 0.0022
                  children [ Shape {{ appearance USE DarkSteel geometry Cylinder {{ height 0.0015 radius 0.0014 }} }} ]
                }}
                Transform {{
                  translation 0 -0.008 0.0022
                  children [ Shape {{ appearance USE DarkSteel geometry Cylinder {{ height 0.0015 radius 0.0014 }} }} ]
                }}
              ]
            }}
            # 3 LM8UU linear bearing collars
{carriage_bearings_str}
            # Forward shoulder shelf extending from front (0 deg) rod to Joint 1 pivot
            Transform {{
              translation {fmt(0.5 * (rod_r_circle + shoulder_x))} 0 0
              children [
                Shape {{
                  appearance USE YellowPLA
                  geometry Box {{ size {fmt(shoulder_x - rod_r_circle + 0.016)} 0.052 {fmt(carriage_t)} }}
                }}
              ]
            }}
            Transform {{
              translation {fmt(shoulder_x)} 0 0
              children [
                Shape {{
                  appearance USE YellowPLA
                  geometry Cylinder {{ height {fmt(carriage_t)} radius 0.026 }}
                }}
              ]
            }}
            # Two sloped yellow triangular reinforcing ribs on top of Z-carriage
            Transform {{
              translation 0.012 0.026 {fmt(carriage_t * 0.5 + 0.004)}
              rotation 0 0 1 -0.52
              children [
                Shape {{
                  appearance USE YellowPLA
                  geometry Box {{ size 0.078 0.007 0.010 }}
                }}
              ]
            }}
            Transform {{
              translation 0.012 -0.026 {fmt(carriage_t * 0.5 + 0.004)}
              rotation 0 0 1 0.52
              children [
                Shape {{
                  appearance USE YellowPLA
                  geometry Box {{ size 0.078 0.007 0.010 }}
                }}
              ]
            }}
            # Upper X & Y NEMA-17 motors mounted underneath the Z-carriage
{carriage_motor_mounts_str}
{make_nema17(m_x, -m_y, m_z, flip_z=False, indent="            ")}
{make_nema17(m_x, m_y, m_z, flip_z=False, indent="            ")}
{upper_shaft_ext_str}
            # 20T aluminum GT2 pulleys on motor shafts (lower tier = Y, upper tier = X)
{make_gt2_motor_pulley(m_x, -m_y, z_tier1, motor_pulley_r, belt_h, indent="            ")}
{make_gt2_motor_pulley(m_x, m_y, z_tier2, motor_pulley_r, belt_h, indent="            ")}
            # Closed-loop GT2 toothed timing belts to coaxial shoulder pulley stack
{belt1_str}
{belt2_str}
            # Z-axis Homing TouchSensor bumper on bottom of rear -Y NEMA-17 motor (hits static switch on middle plate)
            TouchSensor {{
              translation {fmt(m_x)} {fmt(-m_y)} {fmt(m_z - 0.020)}
              name "z_limit_switch"
              type "bumper"
              boundingObject Box {{ size 0.038 0.038 0.004 }}
            }}
            # Y-axis (Joint 1) Homing Microswitch (TouchSensor) protruding cleanly outside +Y rib near (+120 deg) column
{make_microswitch(-0.006, 0.042, carriage_t * 0.5 + 0.0075, rot_str="0 0 1 1.570796", sensor_name="joint1_limit_switch", indent="            ")}

            # ==================================================================
            # JOINT 1: UPPER ARM (L1) — 270 deg sweep (+-135 deg)
            # ==================================================================
            HingeJoint {{
              jointParameters HingeJointParameters {{
                axis 0 0 1
                anchor {fmt(shoulder_x)} 0 {fmt(link1_z_rel)}
              }}
              device [
                RotationalMotor {{
                  name "joint1_motor"
                  minPosition -2.35619
                  maxPosition 2.35619
                  maxVelocity 3.0
                  maxTorque 10
                }}
                PositionSensor {{
                  name "joint1_sensor"
                }}
              ]
              endPoint DEF Link1UpperArm Solid {{
                translation {fmt(shoulder_x)} 0 {fmt(link1_z_rel)}
                name "link1_upper_arm"
                children [
                  # Coaxial 2-tier black plastic toothed pulley stack (lower = Y, upper = X)
                  Transform {{
                    translation 0 0 {fmt(-belt_h * 0.5 - 0.0035)}
                    children [
                      Shape {{
                        appearance USE AluminumSilver
                        geometry Cylinder {{ height 0.003 radius 0.013 }}
                      }}
                    ]
                  }}
{coaxial_pulleys_str}
                  # Silver separation bearing ring between lower & upper pulley tiers
                  Transform {{
                    translation 0 0 {fmt(tier_offset * 0.5)}
                    children [
                      Shape {{
                        appearance USE AluminumSilver
                        geometry Cylinder {{ height 0.002 radius 0.013 }}
                      }}
                    ]
                  }}
                  # Shoulder bearing shaft spanning all 3 coaxial tiers
                  Transform {{
                    translation 0 0 {fmt(tier_offset)}
                    children [
                      Shape {{
                        appearance USE ChromeSteel
                        geometry Cylinder {{ height 0.044 radius 0.004 }}
                      }}
                    ]
                  }}
                  # Upper arm main body (top surface sits ~2 mm below Belt 3)
                  Transform {{
                    translation {fmt(l1_mid_x)} 0 {fmt(l1_beam_z)}
                    children [
                      Shape {{
                        appearance USE BlackPLA
                        geometry Box {{ size {fmt(L1)} {fmt(l1_w)} {fmt(l1_t)} }}
                      }}
                    ]
                  }}
                  Transform {{
                    translation 0 0 {fmt(l1_beam_z)}
                    children [
                      Shape {{
                        appearance USE BlackPLA
                        geometry Cylinder {{ height {fmt(l1_t)} radius {fmt(l1_w * 0.5)} }}
                      }}
                    ]
                  }}
                  Transform {{
                    translation {fmt(L1)} 0 {fmt(l1_beam_z)}
                    children [
                      Shape {{
                        appearance USE BlackPLA
                        geometry Cylinder {{ height {fmt(l1_t)} radius {fmt(l1_w * 0.5)} }}
                      }}
                    ]
                  }}
                  # Thin silver bearing washer & compact elbow axle pin supporting the single elbow pulley
                  Transform {{
                    translation {fmt(L1)} 0 {fmt(l1_beam_z + l1_t * 0.5 + 0.0005)}
                    children [
                      Shape {{
                        appearance USE AluminumSilver
                        geometry Cylinder {{ height 0.0015 radius 0.014 }}
                      }}
                    ]
                  }}
                  Transform {{
                    translation {fmt(L1)} 0 {fmt(l1_beam_z + 0.006)}
                    children [
                      Shape {{
                        appearance USE ChromeSteel
                        geometry Cylinder {{ height 0.036 radius 0.004 }}
                      }}
                    ]
                  }}
                  # Belt 3: closed-loop GT2 toothed belt from Shoulder Tier 3 to Elbow Tier 2
{belt3_str}
                  # Trigger tab on +Y side of Link 1 to actuate joint1_limit_switch at +133 deg
                  Transform {{
                    translation 0.095 0.027 {fmt(l1_beam_z)}
                    children [ Shape {{ appearance USE BlackPLA geometry Box {{ size 0.010 0.016 0.012 }} }} ]
                  }}
                  # X-axis (Joint 2) Homing Microswitch (TouchSensor) on -Y side of Link 1
{make_microswitch(0.095, -l1_w * 0.5 - 0.0025, l1_beam_z + 0.004, rot_str="1 0 0 1.570796", sensor_name="joint2_limit_switch", indent="                  ")}
                  # Two vertical steel guide/stop pins & side M3 screw on Link 1 (Rec2.mp4)
                  Transform {{
                    translation 0.034 0 {fmt(l1_beam_z + l1_t * 0.5 + 0.010)}
                    children [ Shape {{ appearance USE ChromeSteel geometry Cylinder {{ height 0.020 radius 0.0015 }} }} ]
                  }}
                  Transform {{
                    translation 0.064 0 {fmt(l1_beam_z + l1_t * 0.5 + 0.010)}
                    children [ Shape {{ appearance USE ChromeSteel geometry Cylinder {{ height 0.020 radius 0.0015 }} }} ]
                  }}
                  Transform {{
                    translation 0.088 {fmt(-l1_w * 0.5 - 0.0006)} {fmt(l1_beam_z)}
                    rotation 1 0 0 1.570796
                    children [ Shape {{ appearance USE ChromeSteel geometry Cylinder {{ height 0.0015 radius 0.0022 }} }} ]
                  }}

                  # ============================================================
                  # JOINT 2: FOREARM (L2) — 250 deg sweep (+-125 deg)
                  # ============================================================
                  HingeJoint {{
                    jointParameters HingeJointParameters {{
                      axis 0 0 1
                      anchor {fmt(L1)} 0 {fmt(link2_z_rel)}
                    }}
                    device [
                      RotationalMotor {{
                        name "joint2_motor"
                        minPosition -2.18166
                        maxPosition 2.18166
                        maxVelocity 4.0
                        maxTorque 8
                      }}
                      PositionSensor {{
                        name "joint2_sensor"
                      }}
                    ]
                    endPoint DEF Link2Forearm Solid {{
                      translation {fmt(L1)} 0 {fmt(link2_z_rel)}
                      name "link2_forearm"
                      children [
                        # Elbow Upper Tier (Tier 2 of 2nd circular drum, driven by Belt 3)
{make_coaxial_pulley_tier(0.0, pulley_r, belt_h, "                        ")}
                        # Forearm rounded hub & tapered body (above Elbow Tier 2)
                        Transform {{
                          translation 0 0 {fmt(l2_beam_z)}
                          children [
                            Shape {{
                              appearance USE BlackPLA
                              geometry Cylinder {{ height {fmt(l2_t)} radius {fmt(l2_w * 0.55)} }}
                            }}
                          ]
                        }}
                        Transform {{
                          translation {fmt(l2_mid_x)} 0 {fmt(l2_beam_z)}
                          children [
                            Shape {{
                              appearance USE BlackPLA
                              geometry Box {{ size {fmt(L2)} {fmt(l2_w)} {fmt(l2_t)} }}
                            }}
                          ]
                        }}
                        Transform {{
                          translation {fmt(L2)} 0 {fmt(l2_beam_z)}
                          children [
                            Shape {{
                              appearance USE BlackPLA
                              geometry Cylinder {{ height {fmt(l2_t)} radius {fmt(l2_w * 0.45)} }}
                            }}
                          ]
                        }}
                        # Downward Trigger Pin & lug on -Y side of Link 2 to activate X-axis microswitch at -123 deg
                        Transform {{
                          translation 0.038 -0.0155 {fmt(l2_beam_z - 0.004)}
                          children [
                            Shape {{
                              appearance USE BlackPLA
                              geometry Box {{ size 0.008 0.007 0.008 }}
                            }}
                          ]
                        }}
                        Transform {{
                          translation 0.038 -0.0165 0.0
                          children [
                            Shape {{
                              appearance USE ChromeSteel
                              geometry Cylinder {{ height 0.024 radius 0.0022 }}
                            }}
                          ]
                        }}
                        # Servo 1: Wrist rotation micro-servo mounted upright at tip of Link 2 (top half visible above arm, shaft pointing -Z)
{make_micro_servo(L2 - 0.002, 0.0, l2_beam_z + 0.011, rot_str="0 1 0 1.570796", indent="                        ")}
                        Transform {{
                          translation {fmt(L2 - 0.016)} 0.005 {fmt(l2_beam_z + l2_t * 0.5 + 0.0005)}
                          children [ Shape {{ appearance USE ChromeSteel geometry Cylinder {{ height 0.002 radius 0.0014 }} }} ]
                        }}
                        Transform {{
                          translation {fmt(L2 + 0.012)} -0.005 {fmt(l2_beam_z + l2_t * 0.5 + 0.0005)}
                          children [ Shape {{ appearance USE ChromeSteel geometry Cylinder {{ height 0.002 radius 0.0014 }} }} ]
                        }}

                        # ======================================================
                        # WRIST ROTATION JOINT (VERTICAL Z-AXIS)
                        # ======================================================
                        HingeJoint {{
                          jointParameters HingeJointParameters {{
                            axis 0 0 1
                            anchor {fmt(wrist_rel_x)} 0 {fmt(wrist_rel_z)}
                          }}
                          device [
                            RotationalMotor {{
                              name "wrist_motor"
                              minPosition -1.5708
                              maxPosition 1.5708
                              maxVelocity 5.0
                              maxTorque 2
                            }}
                            PositionSensor {{
                              name "wrist_sensor"
                            }}
                          ]
                          endPoint DEF WristAssembly Solid {{
                            translation {fmt(wrist_rel_x)} 0 {fmt(wrist_rel_z)}
                            name "wrist_assembly"
                            children [
                              # 3D-printed black L-shaped wrist piece bolted to Servo 1 downward shaft
                              Transform {{
                                translation 0 0 -0.003
                                children [
                                  Shape {{
                                    appearance USE BlackPLA
                                    geometry Cylinder {{ height 0.006 radius 0.012 }}
                                  }}
                                  Transform {{
                                    translation 0 0 -0.0025
                                    children [
                                      Shape {{
                                        appearance USE ChromeSteel
                                        geometry Cylinder {{ height 0.002 radius 0.0022 }}
                                      }}
                                    ]
                                  }}
                                ]
                              }}
                              Transform {{
                                translation 0.006 0 -0.003
                                children [
                                  Shape {{
                                    appearance USE BlackPLA
                                    geometry Box {{ size 0.024 0.028 0.006 }}
                                  }}
                                ]
                              }}
                              # Arched black gripper wing bracket holding Servo 2 & bearing jaw (Rec2.mp4)
                              Transform {{
                                translation 0.015 0 -0.019
                                children [
                                  Shape {{
                                    appearance USE BlackPLA
                                    geometry Box {{ size 0.007 0.044 0.026 }}
                                  }}
                                  Transform {{
                                    translation 0 0.024 -0.008
                                    rotation 1 0 0 -0.42
                                    children [ Shape {{ appearance USE BlackPLA geometry Box {{ size 0.007 0.024 0.016 }} }} ]
                                  }}
                                  Transform {{
                                    translation 0 -0.024 -0.008
                                    rotation 1 0 0 0.42
                                    children [ Shape {{ appearance USE BlackPLA geometry Box {{ size 0.007 0.024 0.016 }} }} ]
                                  }}
                                ]
                              }}
                              # Servo 2: Translucent blue SG90 gripper servo recessed behind +Y jaw (Rec2.mp4)
{make_micro_servo(grip_pivot_x - 0.0205, grip_pivot_y, grip_pivot_z, rot_str="0 0 1 0", body_app="USE ServoBlue", indent="                              ")}
                              # Miniature ball bearing & M3 bolt on -Y side of wrist plate for passive jaw
                              Transform {{
                                translation {fmt(grip_pivot_x - 0.005)} {fmt(-grip_pivot_y)} {fmt(grip_pivot_z)}
                                rotation 0 1 0 1.570796
                                children [
                                  Shape {{
                                    appearance USE AluminumSilver
                                    geometry Cylinder {{ height 0.005 radius 0.0052 }}
                                  }}
                                  Shape {{
                                    appearance USE ChromeSteel
                                    geometry Cylinder {{ height 0.008 radius 0.0022 }}
                                  }}
                                ]
                              }}

                              # ================================================
                              # GEARED YELLOW 2-FINGER GRIPPER (LEFT +Y)
                              # ================================================
                              HingeJoint {{
                                jointParameters HingeJointParameters {{
                                  axis 1 0 0
                                  anchor {fmt(grip_pivot_x)} {fmt(grip_pivot_y)} {fmt(grip_pivot_z)}
                                }}
                                device [
                                  RotationalMotor {{
                                    name "gripper_left_motor"
                                    minPosition -0.8
                                    maxPosition 0.6
                                    maxVelocity 4.0
                                    maxTorque 1.5
                                  }}
                                  PositionSensor {{
                                    name "gripper_left_sensor"
                                  }}
                                ]
                                endPoint DEF GripperLeftJaw Solid {{
                                  translation {fmt(grip_pivot_x)} {fmt(grip_pivot_y)} {fmt(grip_pivot_z)}
                                  name "gripper_left_jaw"
                                  children [
{make_jaw_geometry(1, jaw_len, jaw_thick, gear_r, is_servo_driven=True, indent="                                    ")}
                                  ]
                                  boundingObject Transform {{
                                    translation 0 0.012 {fmt(-jaw_len * 0.48)}
                                    children [
                                      Box {{ size {fmt(jaw_thick * 0.8)} 0.014 {fmt(jaw_len * 0.7)} }}
                                    ]
                                  }}
                                  physics Physics {{
                                    density -1
                                    mass 0.03
                                  }}
                                }}
                              }}

                              # ================================================
                              # GEARED YELLOW 2-FINGER GRIPPER (RIGHT -Y)
                              # ================================================
                              HingeJoint {{
                                jointParameters HingeJointParameters {{
                                  axis 1 0 0
                                  anchor {fmt(grip_pivot_x)} {fmt(-grip_pivot_y)} {fmt(grip_pivot_z)}
                                }}
                                device [
                                  RotationalMotor {{
                                    name "gripper_right_motor"
                                    minPosition -0.6
                                    maxPosition 0.8
                                    maxVelocity 4.0
                                    maxTorque 1.5
                                  }}
                                  PositionSensor {{
                                    name "gripper_right_sensor"
                                  }}
                                ]
                                endPoint DEF GripperRightJaw Solid {{
                                  translation {fmt(grip_pivot_x)} {fmt(-grip_pivot_y)} {fmt(grip_pivot_z)}
                                  name "gripper_right_jaw"
                                  children [
{make_jaw_geometry(-1, jaw_len, jaw_thick, gear_r, is_servo_driven=False, indent="                                    ")}
                                  ]
                                  boundingObject Transform {{
                                    translation 0 -0.012 {fmt(-jaw_len * 0.48)}
                                    children [
                                      Box {{ size {fmt(jaw_thick * 0.8)} 0.014 {fmt(jaw_len * 0.7)} }}
                                    ]
                                  }}
                                  physics Physics {{
                                    density -1
                                    mass 0.03
                                  }}
                                }}
                              }}
                            ]
                            boundingObject Transform {{
                              translation 0.012 0 -0.016
                              children [
                                Box {{ size 0.016 0.028 0.020 }}
                              ]
                            }}
                            physics Physics {{
                              density -1
                              mass 0.08
                            }}
                          }}
                        }}
                      ]
                      boundingObject Group {{
                        children [
                          Transform {{
                            translation {fmt(l2_mid_x)} 0 {fmt(l2_beam_z + 0.0005)}
                            children [
                              Box {{ size {fmt(L2 * 0.75)} {fmt(l2_w * 0.84)} 0.010 }}
                            ]
                          }}
                          Transform {{
                            translation 0.038 -0.0165 -0.003
                            children [
                              Cylinder {{ height 0.018 radius 0.003 }}
                            ]
                          }}
                        ]
                      }}
                      physics Physics {{
                        density -1
                        mass 0.25
                      }}
                    }}
                  }}
                ]
                boundingObject Group {{
                  children [
                    Transform {{
                      translation {fmt(l1_mid_x)} 0 {fmt(l1_beam_z - 0.0005)}
                      children [
                        Box {{ size {fmt(L1 * 0.80)} {fmt(l1_w * 0.90)} 0.013 }}
                      ]
                    }}
                    Transform {{
                      translation 0.095 0.027 {fmt(l1_beam_z - 0.0005)}
                      children [
                        Box {{ size 0.010 0.016 0.013 }}
                      ]
                    }}
                  ]
                }}
                physics Physics {{
                  density -1
                  mass 0.35
                }}
              }}
            }}
          ]
          boundingObject Transform {{
            translation 0 0 0
            children [
              Box {{ size 0.085 0.085 0.010 }}
            ]
          }}
          physics Physics {{
            density -1
            mass 0.60
          }}
        }}
      }}
    ]
    boundingObject Transform {{
      translation 0 0 {fmt(base_h * 0.5)}
      children [
        Cylinder {{ height {fmt(base_h)} radius {fmt(base_r * 0.95)} }}
      ]
    }}
  }}
}}
"""
    return proto


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    sim_dir = os.path.dirname(script_dir)
    dims_path = os.path.join(sim_dir, "dimensions.json")
    protos_dir = os.path.join(sim_dir, "protos")
    out_path = os.path.join(protos_dir, "ScaraRobot.proto")

    with open(dims_path, "r", encoding="utf-8") as f:
        dims = json.load(f)

    os.makedirs(protos_dir, exist_ok=True)
    proto_text = generate_proto(dims)
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(proto_text)

    print(f"Generated {out_path} from {dims_path}")


if __name__ == "__main__":
    main()
