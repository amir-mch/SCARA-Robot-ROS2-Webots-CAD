"""
Kinematics, Workspace Guard, and Damped Jacobian Core for the SCARA Robot.

Physical calibrated geometry (in mm / degrees, relative to Shoulder IK Origin):
  - L1 (Y-axis upper arm) : 130.0 mm, Joint 1 limits: [-135.0, +135.0] deg
  - L2 (X-axis forearm)   : 100.0 mm, Joint 2 limits: [-125.0, +125.0] deg
  - Z-axis carriage       : [132.0, 225.0] mm
  - Wrist (Z-rotation)    : [-90.0, +90.0] deg
  - Gripper jaws          : [-34.0, +34.0] deg
  - Tower Keep-Out circle : centered at (-85.0, 0.0) mm, radius 75.0 mm
"""

import math

L1_MM = 130.0
L2_MM = 100.0
SHOULDER_OFFSET_X_MM = 85.0

J1_MIN_DEG, J1_MAX_DEG = -135.0, 135.0
J2_MIN_DEG, J2_MAX_DEG = -125.0, 125.0
Z_MIN_MM, Z_MAX_MM = 132.0, 225.0
WRIST_MIN_DEG, WRIST_MAX_DEG = -90.0, 90.0
GRIPPER_MIN_DEG, GRIPPER_MAX_DEG = -34.0, 34.0

TOWER_CENTER_XY_MM = (-SHOULDER_OFFSET_X_MM, 0.0)
TOWER_KEEPOUT_RADIUS_MM = 75.0
WRIST_CLEARANCE_MM = 20.0  # forearm/wrist half-envelope around tip


def clamp(val, lo, hi):
    return max(lo, min(hi, float(val)))


def forward_kinematics_mm(j1_deg, j2_deg):
    """Return (x_mm, y_mm) of the wrist center in Shoulder IK coordinates."""
    t1 = math.radians(j1_deg)
    t2 = math.radians(j2_deg)
    x = L1_MM * math.cos(t1) + L2_MM * math.cos(t1 + t2)
    y = L1_MM * math.sin(t1) + L2_MM * math.sin(t1 + t2)
    return x, y


def _segment_point_distance(p0, p1, q):
    """Minimum Euclidean distance from point q to line segment p0->p1."""
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    len_sq = dx * dx + dy * dy
    if len_sq <= 1e-12:
        return math.hypot(q[0] - p0[0], q[1] - p0[1])
    t = clamp(((q[0] - p0[0]) * dx + (q[1] - p0[1]) * dy) / len_sq, 0.0, 1.0)
    cx = p0[0] + t * dx
    cy = p0[1] + t * dy
    return math.hypot(q[0] - cx, q[1] - cy)


def is_pose_safe(j1_deg, j2_deg, z_mm):
    """Check joint limits and tower keep-out collision for a candidate pose."""
    if not (J1_MIN_DEG <= j1_deg <= J1_MAX_DEG):
        return False, f"J1={j1_deg:.1f} deg outside [{J1_MIN_DEG}, {J1_MAX_DEG}]"
    if not (J2_MIN_DEG <= j2_deg <= J2_MAX_DEG):
        return False, f"J2={j2_deg:.1f} deg outside [{J2_MIN_DEG}, {J2_MAX_DEG}]"
    if not (Z_MIN_MM <= z_mm <= Z_MAX_MM):
        return False, f"Z={z_mm:.1f} mm outside [{Z_MIN_MM}, {Z_MAX_MM}]"

    t1 = math.radians(j1_deg)
    elbow = (L1_MM * math.cos(t1), L1_MM * math.sin(t1))
    wrist = forward_kinematics_mm(j1_deg, j2_deg)

    # Check forearm segment (elbow -> wrist) against Tower Keep-Out circle
    d_tower = _segment_point_distance(elbow, wrist, TOWER_CENTER_XY_MM)
    if d_tower < (TOWER_KEEPOUT_RADIUS_MM + WRIST_CLEARANCE_MM):
        return False, f"Forearm/wrist too close to tower ({d_tower:.1f} mm)"
    return True, "OK"


def solve_smart_ik(x_mm, y_mm, z_mm, curr_j1_deg=0.0, curr_j2_deg=0.0, elbow="auto"):
    """
    Solve analytical SCARA IK with joint-limit filtering, tower keep-out guard,
    and minimum-joint-displacement elbow selection.
    elbow: 'auto', 'up' (j2 >= 0), or 'down' (j2 <= 0).
    Returns (j1_deg, j2_deg, z_mm) or raises ValueError.
    """
    if not (Z_MIN_MM <= z_mm <= Z_MAX_MM):
        raise ValueError(f"Target Z={z_mm:.1f} mm outside [{Z_MIN_MM}, {Z_MAX_MM}] mm")

    d_sq = x_mm * x_mm + y_mm * y_mm
    d = math.sqrt(d_sq)
    r_max = L1_MM + L2_MM
    r_min_geom = abs(L1_MM - L2_MM)
    r_min_joint = math.sqrt(L1_MM**2 + L2_MM**2 + 2 * L1_MM * L2_MM * math.cos(math.radians(J2_MAX_DEG)))

    if d > r_max + 1e-6:
        raise ValueError(f"Target ({x_mm:.1f}, {y_mm:.1f}) out of reach: {d:.1f} mm > R_max {r_max:.1f} mm")
    if d < r_min_geom - 1e-6:
        raise ValueError(f"Target ({x_mm:.1f}, {y_mm:.1f}) inside inner radius: {d:.1f} mm")

    cos_t2 = clamp((d_sq - L1_MM**2 - L2_MM**2) / (2.0 * L1_MM * L2_MM), -1.0, 1.0)
    t2_abs = math.acos(cos_t2)

    candidates = []
    branch_signs = (1.0, -1.0) if elbow == "auto" else ((1.0,) if elbow == "up" else (-1.0,))
    reasons = []
    for s in branch_signs:
        t2 = s * t2_abs
        t1 = math.atan2(y_mm, x_mm) - math.atan2(L2_MM * math.sin(t2), L1_MM + L2_MM * math.cos(t2))
        j1_d = math.degrees((t1 + math.pi) % (2.0 * math.pi) - math.pi)
        j2_d = math.degrees((t2 + math.pi) % (2.0 * math.pi) - math.pi)
        ok, msg = is_pose_safe(j1_d, j2_d, z_mm)
        if ok:
            cost = abs(j1_d - curr_j1_deg) + abs(j2_d - curr_j2_deg)
            candidates.append((cost, j1_d, j2_d))
        else:
            reasons.append(msg)

    if not candidates:
        extra = f" (R_min at +-125 deg is {r_min_joint:.1f} mm)" if d < r_min_joint else ""
        raise ValueError(f"No valid IK solution for ({x_mm:.1f}, {y_mm:.1f}, {z_mm:.1f}){extra}: {'; '.join(reasons)}")

    candidates.sort(key=lambda c: c[0])
    _, best_j1, best_j2 = candidates[0]
    return best_j1, best_j2, float(z_mm)


def sample_cartesian_line(start_xyz, end_xyz, curr_j1_deg, curr_j2_deg, elbow="auto", step_mm=2.5):
    """
    Pre-validate and sample a straight Cartesian path into continuous joint waypoints.
    Raises ValueError if any intermediate point is unreachable or unsafe.
    """
    sx, sy, sz = start_xyz
    ex, ey, ez = end_xyz
    dist = math.sqrt((ex - sx) ** 2 + (ey - sy) ** 2 + (ez - sz) ** 2)
    n_steps = max(1, int(math.ceil(dist / step_mm)))

    waypoints = []
    j1_ref, j2_ref = curr_j1_deg, curr_j2_deg
    for i in range(1, n_steps + 1):
        t = i / float(n_steps)
        px = sx + (ex - sx) * t
        py = sy + (ey - sy) * t
        pz = sz + (ez - sz) * t
        j1_d, j2_d, pz = solve_smart_ik(px, py, pz, j1_ref, j2_ref, elbow=elbow)
        if abs(j1_d - j1_ref) > 45.0 or abs(j2_d - j2_ref) > 45.0:
            raise ValueError("Cartesian path crosses a joint discontinuity or flip; use MOVE_PTP instead.")
        waypoints.append((j1_d, j2_d, pz))
        j1_ref, j2_ref = j1_d, j2_d
    return waypoints


def damped_jacobian_ik_vel(j1_deg, j2_deg, vx_mms, vy_mms, damping=12.0):
    """
    Compute joint angular velocities (vj1_dps, vj2_dps) from Cartesian velocity (vx, vy) mm/s
    using Damped Least Squares J^T (J J^T + lambda^2 I)^-1 v to prevent singularity spikes.
    """
    t1 = math.radians(j1_deg)
    t12 = math.radians(j1_deg + j2_deg)
    s1, c1 = math.sin(t1), math.cos(t1)
    s12, c12 = math.sin(t12), math.cos(t12)

    j11 = -L1_MM * s1 - L2_MM * s12
    j12 = -L2_MM * s12
    j21 = L1_MM * c1 + L2_MM * c12
    j22 = L2_MM * c12

    # A = J * J^T + damping^2 * I (2x2 symmetric positive definite)
    lam2 = damping * damping
    a11 = j11 * j11 + j12 * j12 + lam2
    a12 = j11 * j21 + j12 * j22
    a22 = j21 * j21 + j22 * j22 + lam2

    det = a11 * a22 - a12 * a12
    inv11 = a22 / det
    inv12 = -a12 / det
    inv22 = a11 / det

    w1 = inv11 * vx_mms + inv12 * vy_mms
    w2 = inv12 * vx_mms + inv22 * vy_mms

    vj1_rad = j11 * w1 + j21 * w2
    vj2_rad = j12 * w1 + j22 * w2
    return math.degrees(vj1_rad), math.degrees(vj2_rad)
