#!/usr/bin/env python3
"""
SCARA Robot — Unified Multi-Mode Motion Controller (Webots R2025a).

Starts idle (does NOT auto-home on simulation start) and executes commands
received over JSON/TCP (127.0.0.1:9876):
  - HOME       : Command-triggered 2-stage Seek -> Back-off -> Slow Latch (stays at zeros)
  - MOVE_JOINT : Time-synchronized S-curve joint motion with safety guard
  - MOVE_PTP   : Smart IK + time-synchronized S-curve joint motion
  - MOVE_LINE  : Pre-validated straight Cartesian line interpolation
  - JOG_JOINT  : Velocity jog with smooth soft-limit braking
  - JOG_CART   : Damped-Jacobian Cartesian velocity jog with soft-limit braking
  - WRIST      : Wrist angle control [-90, +90] deg
  - GRIPPER    : Symmetrical gripper jaw angle [-34, +34] deg
  - PICK_PLACE : Automated Pick & Place state machine
  - STOP       : Immediate controlled freeze
  - STATUS     : Query current state, pose, IK XY, and limit switches
"""

import json
import math
import socket
from controller import Robot

from kinematics_core import (
    GRIPPER_MAX_DEG,
    GRIPPER_MIN_DEG,
    J1_MAX_DEG,
    J1_MIN_DEG,
    J2_MAX_DEG,
    J2_MIN_DEG,
    WRIST_MAX_DEG,
    WRIST_MIN_DEG,
    Z_MAX_MM,
    Z_MIN_MM,
    clamp,
    damped_jacobian_ik_vel,
    forward_kinematics_mm,
    is_pose_safe,
    sample_cartesian_line,
    solve_smart_ik,
)


def s_curve_s(u):
    """Minimum-jerk 5th-order polynomial S-curve s(u) in [0, 1]."""
    u = clamp(u, 0.0, 1.0)
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


class HomingAxis:
    """Two-stage (Seek -> Back-off -> Slow Latch -> Hold Home Zero) axis machine."""

    def __init__(self, name, motor, sensor, switch, seek_vel, latch_vel, backoff_dist, min_pos, max_pos, unit_scale, unit_label):
        self.name = name
        self.motor = motor
        self.sensor = sensor
        self.switch = switch
        self.seek_vel = float(seek_vel)
        self.latch_vel = float(latch_vel)
        self.backoff_dist = abs(float(backoff_dist))
        self.min_pos = float(min_pos)
        self.max_pos = float(max_pos)
        self.unit_scale = float(unit_scale)
        self.unit_label = unit_label
        self.phase = "INIT"
        self.phase_start_t = 0.0
        self.backoff_target = None
        self.home_pos = None
        self.error_msg = None

    def _clamp(self, pos):
        return max(self.min_pos, min(self.max_pos, float(pos)))

    def _pressed(self):
        return self.switch.getValue() > 0.5

    def _set_vel(self, v):
        self.motor.setPosition(float("inf"))
        self.motor.setVelocity(float(v))

    def _set_pos(self, pos, vel=None):
        mv = self.motor.getMaxVelocity()
        self.motor.setVelocity(mv if vel is None else min(abs(vel), mv))
        self.motor.setPosition(self._clamp(pos))

    def start(self, now):
        self.phase = "SEEK"
        self.phase_start_t = now
        if self._pressed():
            self._enter_backoff(now)
        else:
            self._set_vel(self.seek_vel)

    def _enter_backoff(self, now):
        curr = self.sensor.getValue()
        direction = -1.0 if self.seek_vel > 0.0 else 1.0
        self.backoff_target = self._clamp(curr + direction * self.backoff_dist)
        self._set_pos(self.backoff_target, vel=abs(self.seek_vel))
        self.phase = "BACKOFF"
        self.phase_start_t = now

    def update(self, now):
        curr = self.sensor.getValue()
        pressed = self._pressed()
        elapsed = now - self.phase_start_t

        if self.phase == "SEEK":
            if pressed:
                self._enter_backoff(now)
                return "RUNNING"
            if elapsed > 12.0:
                self._set_pos(curr)
                self.phase = "FAIL"
                self.error_msg = f"{self.name} SEEK timeout"
                return "FAIL"
            return "RUNNING"

        if self.phase == "BACKOFF":
            tol = 0.0015 if self.unit_label == "mm" else 0.015
            if not pressed and abs(curr - self.backoff_target) <= tol:
                self.phase = "LATCH"
                self.phase_start_t = now
                self._set_vel(self.latch_vel)
                return "RUNNING"
            if elapsed > 12.0:
                self._set_pos(curr)
                self.phase = "FAIL"
                self.error_msg = f"{self.name} BACKOFF timeout"
                return "FAIL"
            return "RUNNING"

        if self.phase == "LATCH":
            if pressed:
                self.home_pos = curr
                self._set_pos(self.home_pos, vel=abs(self.latch_vel))
                self.phase = "DONE"
                return "DONE"
            if elapsed > 12.0:
                self._set_pos(curr)
                self.phase = "FAIL"
                self.error_msg = f"{self.name} LATCH timeout"
                return "FAIL"
            return "RUNNING"

        return self.phase


class CommandServer:
    """Non-blocking newline-delimited JSON TCP server."""

    def __init__(self, host="127.0.0.1", port=9876):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, port))
        self.sock.listen(4)
        self.sock.setblocking(False)
        self.clients = {}  # conn -> buffer

    def poll(self):
        while True:
            try:
                conn, _ = self.sock.accept()
                conn.setblocking(False)
                self.clients[conn] = b""
            except BlockingIOError:
                break

        reqs = []
        dead = []
        for conn in list(self.clients.keys()):
            while True:
                try:
                    data = conn.recv(4096)
                    if not data:
                        dead.append(conn)
                        break
                    self.clients[conn] += data
                except BlockingIOError:
                    break
                except OSError:
                    dead.append(conn)
                    break
            buf = self.clients.get(conn, b"")
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.clients[conn] = buf
                s = line.decode("utf-8", errors="ignore").strip()
                if s:
                    try:
                        reqs.append((conn, json.loads(s)))
                    except json.JSONDecodeError as exc:
                        self.send(conn, {"ok": False, "error": f"Invalid JSON: {exc}"})
        for conn in dead:
            self.clients.pop(conn, None)
            try:
                conn.close()
            except OSError:
                pass
        return reqs

    def send(self, conn, obj):
        try:
            conn.sendall((json.dumps(obj, separators=(",", ":")) + "\n").encode("utf-8"))
        except OSError:
            pass


class ScaraMotionController:
    """Unified multi-mode SCARA motion controller."""

    def __init__(self):
        self.robot = Robot()
        self.ts = int(self.robot.getBasicTimeStep())

        self.z_motor = self.robot.getDevice("z_motor")
        self.j1_motor = self.robot.getDevice("joint1_motor")
        self.j2_motor = self.robot.getDevice("joint2_motor")
        self.wrist_motor = self.robot.getDevice("wrist_motor")
        self.grip_l = self.robot.getDevice("gripper_left_motor")
        self.grip_r = self.robot.getDevice("gripper_right_motor")

        self.z_sensor = self.robot.getDevice("z_sensor")
        self.j1_sensor = self.robot.getDevice("joint1_sensor")
        self.j2_sensor = self.robot.getDevice("joint2_sensor")
        self.wrist_sensor = self.robot.getDevice("wrist_sensor")
        self.grip_l_sensor = self.robot.getDevice("gripper_left_sensor")
        self.grip_r_sensor = self.robot.getDevice("gripper_right_sensor")

        self.sw_z = self.robot.getDevice("z_limit_switch")
        self.sw_j1 = self.robot.getDevice("joint1_limit_switch")
        self.sw_j2 = self.robot.getDevice("joint2_limit_switch")

        for dev in (
            self.z_sensor,
            self.j1_sensor,
            self.j2_sensor,
            self.wrist_sensor,
            self.grip_l_sensor,
            self.grip_r_sensor,
            self.sw_z,
            self.sw_j1,
            self.sw_j2,
        ):
            dev.enable(self.ts)

        # First step to populate sensors, then freeze at startup pose (IDLE, unhomed)
        self.robot.step(self.ts)
        self._hold_current_pose()

        self.state = "IDLE"
        self.homed = False
        self.home_refs = None
        self.last_error = None

        # Active trajectory / mode state
        self.homing_axes = []
        self.homing_idx = 0

        self.traj = None
        self.jog_cmd = None
        self.pp_plan = None

        self.server = CommandServer("127.0.0.1", 9876)
        print("[SCARA] Motion controller ready in IDLE (waiting for commands on 127.0.0.1:9876).", flush=True)

    def _read_deg_mm(self):
        z_mm = self.z_sensor.getValue() * 1000.0
        j1_deg = math.degrees(self.j1_sensor.getValue())
        j2_deg = math.degrees(self.j2_sensor.getValue())
        w_deg = math.degrees(self.wrist_sensor.getValue())
        g_deg = math.degrees(0.5 * (self.grip_l_sensor.getValue() - self.grip_r_sensor.getValue()))
        x_mm, y_mm = forward_kinematics_mm(j1_deg, j2_deg)
        return {
            "t": round(self.robot.getTime(), 3),
            "state": self.state,
            "homed": self.homed,
            "joints": {
                "j1_deg": round(j1_deg, 2),
                "j2_deg": round(j2_deg, 2),
                "z_mm": round(z_mm, 2),
                "wrist_deg": round(w_deg, 2),
                "gripper_deg": round(g_deg, 2),
            },
            "cartesian_mm": {
                "x_mm": round(x_mm, 2),
                "y_mm": round(y_mm, 2),
                "z_mm": round(z_mm, 2),
            },
            "limits": {
                "z": self.sw_z.getValue() > 0.5,
                "j1": self.sw_j1.getValue() > 0.5,
                "j2": self.sw_j2.getValue() > 0.5,
            },
            "home_refs": self.home_refs,
            "last_error": self.last_error,
        }

    def _set_joint_pos_deg_mm(self, j1_deg, j2_deg, z_mm, wrist_deg=None):
        self.z_motor.setVelocity(self.z_motor.getMaxVelocity())
        self.j1_motor.setVelocity(self.j1_motor.getMaxVelocity())
        self.j2_motor.setVelocity(self.j2_motor.getMaxVelocity())

        self.z_motor.setPosition(clamp(z_mm / 1000.0, Z_MIN_MM / 1000.0, Z_MAX_MM / 1000.0))
        self.j1_motor.setPosition(math.radians(clamp(j1_deg, J1_MIN_DEG, J1_MAX_DEG)))
        self.j2_motor.setPosition(math.radians(clamp(j2_deg, J2_MIN_DEG, J2_MAX_DEG)))
        if wrist_deg is not None:
            self.wrist_motor.setVelocity(self.wrist_motor.getMaxVelocity())
            self.wrist_motor.setPosition(math.radians(clamp(wrist_deg, WRIST_MIN_DEG, WRIST_MAX_DEG)))

    def _set_gripper_deg(self, deg):
        rad = math.radians(clamp(deg, GRIPPER_MIN_DEG, GRIPPER_MAX_DEG))
        self.grip_l.setVelocity(self.grip_l.getMaxVelocity())
        self.grip_r.setVelocity(self.grip_r.getMaxVelocity())
        self.grip_l.setPosition(rad)
        self.grip_r.setPosition(-rad)

    def _hold_current_pose(self):
        self.z_motor.setVelocity(self.z_motor.getMaxVelocity())
        self.j1_motor.setVelocity(self.j1_motor.getMaxVelocity())
        self.j2_motor.setVelocity(self.j2_motor.getMaxVelocity())
        self.wrist_motor.setVelocity(self.wrist_motor.getMaxVelocity())
        self.z_motor.setPosition(self.z_sensor.getValue())
        self.j1_motor.setPosition(self.j1_sensor.getValue())
        self.j2_motor.setPosition(self.j2_sensor.getValue())
        self.wrist_motor.setPosition(self.wrist_sensor.getValue())
        self.grip_l.setPosition(self.grip_l_sensor.getValue())
        self.grip_r.setPosition(self.grip_r_sensor.getValue())

    def _start_homing(self):
        self.homed = False
        self.last_error = None
        self.traj = None
        self.jog_cmd = None
        self.pp_plan = None
        self.wrist_motor.setPosition(0.0)
        self._set_gripper_deg(0.0)

        self.homing_axes = [
            HomingAxis("Z-Axis", self.z_motor, self.z_sensor, self.sw_z, -0.05, -0.012, 0.006, 0.132, 0.225, 1000.0, "mm"),
            HomingAxis("X-Axis (J2)", self.j2_motor, self.j2_sensor, self.sw_j2, -1.6, -0.35, 0.15, -2.18166, 2.18166, 180.0 / math.pi, "deg"),
            HomingAxis("Y-Axis (J1)", self.j1_motor, self.j1_sensor, self.sw_j1, 1.4, 0.35, 0.15, -2.35619, 2.35619, 180.0 / math.pi, "deg"),
        ]
        self.homing_idx = 0
        self.homing_axes[0].start(self.robot.getTime())
        self.state = "HOMING"
        print("[SCARA] Commanded HOME -> sequence started (Z -> X -> Y).", flush=True)

    def _start_ptp(self, j1_tgt, j2_tgt, z_tgt, speed_scale=1.0, wrist_lock=False, yaw_deg=0.0):
        ok, msg = is_pose_safe(j1_tgt, j2_tgt, z_tgt)
        if not ok:
            raise ValueError(msg)

        speed_scale = clamp(speed_scale, 0.1, 1.0)
        j1_0 = math.degrees(self.j1_sensor.getValue())
        j2_0 = math.degrees(self.j2_sensor.getValue())
        z_0 = self.z_sensor.getValue() * 1000.0

        # Compute synchronized duration across all 3 axes respecting 1.875 S-curve peak factor
        # J1 max=171.8 deg/s -> avg<=78 deg/s; J2 max=229.1 deg/s -> avg<=104 deg/s; Z max=150 mm/s -> avg<=68 mm/s
        t_j1 = abs(j1_tgt - j1_0) / (78.0 * speed_scale)
        t_j2 = abs(j2_tgt - j2_0) / (104.0 * speed_scale)
        t_z = abs(z_tgt - z_0) / (68.0 * speed_scale)
        dur = max(0.35, t_j1, t_j2, t_z)

        self.traj = {
            "mode": "PTP",
            "t0": self.robot.getTime(),
            "dur": dur,
            "start": (j1_0, j2_0, z_0),
            "end": (j1_tgt, j2_tgt, z_tgt),
            "wrist_lock": bool(wrist_lock),
            "yaw_deg": float(yaw_deg),
        }
        self.state = "MOVING_PTP"

    def _start_line(self, x_mm, y_mm, z_mm, elbow="auto", speed_scale=1.0, wrist_lock=True, yaw_deg=0.0):
        j1_0 = math.degrees(self.j1_sensor.getValue())
        j2_0 = math.degrees(self.j2_sensor.getValue())
        z_0 = self.z_sensor.getValue() * 1000.0
        sx, sy = forward_kinematics_mm(j1_0, j2_0)

        waypoints = sample_cartesian_line((sx, sy, z_0), (x_mm, y_mm, z_mm), j1_0, j2_0, elbow=elbow, step_mm=2.5)
        speed_scale = clamp(speed_scale, 0.1, 1.0)
        dist = math.sqrt((x_mm - sx) ** 2 + (y_mm - sy) ** 2 + (z_mm - z_0) ** 2)
        all_pts = [(j1_0, j2_0, z_0)] + waypoints
        j1_travel = sum(abs(all_pts[i][0] - all_pts[i - 1][0]) for i in range(1, len(all_pts)))
        j2_travel = sum(abs(all_pts[i][1] - all_pts[i - 1][1]) for i in range(1, len(all_pts)))
        dur = max(0.35, dist / (75.0 * speed_scale), j1_travel / (78.0 * speed_scale), j2_travel / (104.0 * speed_scale))

        self.traj = {
            "mode": "LINE",
            "t0": self.robot.getTime(),
            "dur": dur,
            "waypoints": all_pts,
            "wrist_lock": bool(wrist_lock),
            "yaw_deg": float(yaw_deg),
        }
        self.state = "MOVING_LINE"

    def _start_pick_place(self, pick_xyz, place_xyz, safe_z_mm=185.0, wrist_lock=True, yaw_deg=0.0):
        px, py, pz = [float(v) for v in pick_xyz]
        qx, qy, qz = [float(v) for v in place_xyz]
        safe_z = clamp(safe_z_mm, Z_MIN_MM, Z_MAX_MM)

        # Pre-validate IK for both pick and place before executing!
        curr_j1 = math.degrees(self.j1_sensor.getValue())
        curr_j2 = math.degrees(self.j2_sensor.getValue())
        pk_j1, pk_j2, _ = solve_smart_ik(px, py, safe_z, curr_j1, curr_j2)
        solve_smart_ik(px, py, pz, pk_j1, pk_j2)
        pl_j1, pl_j2, _ = solve_smart_ik(qx, qy, safe_z, pk_j1, pk_j2)
        solve_smart_ik(qx, qy, qz, pl_j1, pl_j2)

        self.pp_plan = [
            ("PTP", (px, py, safe_z)),
            ("GRIP", 26.0),
            ("LINE", (px, py, pz)),
            ("GRIP", -12.0),
            ("LINE", (px, py, safe_z)),
            ("PTP", (qx, qy, safe_z)),
            ("LINE", (qx, qy, qz)),
            ("GRIP", 26.0),
            ("LINE", (qx, qy, safe_z)),
        ]
        self.pp_ctx = {"wrist_lock": wrist_lock, "yaw_deg": yaw_deg, "wait_until": None}
        self.state = "PICK_PLACE"
        self._advance_pick_place()

    def _advance_pick_place(self):
        if not self.pp_plan:
            self.state = "IDLE"
            print("[SCARA] PICK_PLACE complete.", flush=True)
            return
        step_type, arg = self.pp_plan.pop(0)
        wl = self.pp_ctx["wrist_lock"]
        yaw = self.pp_ctx["yaw_deg"]
        if step_type == "GRIP":
            self._set_gripper_deg(arg)
            self.pp_ctx["wait_until"] = self.robot.getTime() + 0.45
        elif step_type == "PTP":
            j1, j2, z = solve_smart_ik(
                arg[0], arg[1], arg[2],
                math.degrees(self.j1_sensor.getValue()),
                math.degrees(self.j2_sensor.getValue()),
            )
            self._start_ptp(j1, j2, z, speed_scale=0.9, wrist_lock=wl, yaw_deg=yaw)
            self.state = "PICK_PLACE"
        elif step_type == "LINE":
            self._start_line(arg[0], arg[1], arg[2], speed_scale=0.8, wrist_lock=wl, yaw_deg=yaw)
            self.state = "PICK_PLACE"

    def _apply_jog(self):
        j1_d = math.degrees(self.j1_sensor.getValue())
        j2_d = math.degrees(self.j2_sensor.getValue())
        z_mm = self.z_sensor.getValue() * 1000.0

        if self.jog_cmd["kind"] == "JOINT":
            vj1_d = float(self.jog_cmd.get("vj1_dps", 0.0))
            vj2_d = float(self.jog_cmd.get("vj2_dps", 0.0))
            vz_mm = float(self.jog_cmd.get("vz_mms", 0.0))
        else:
            vx = float(self.jog_cmd.get("vx_mms", 0.0))
            vy = float(self.jog_cmd.get("vy_mms", 0.0))
            vz_mm = float(self.jog_cmd.get("vz_mms", 0.0))
            vj1_d, vj2_d = damped_jacobian_ik_vel(j1_d, j2_d, vx, vy)

        # Soft-limit braking within 6 deg / 6 mm of limits
        def soft_brake(vel, pos, lo, hi, margin=6.0):
            if vel > 0 and pos >= hi:
                return 0.0
            if vel < 0 and pos <= lo:
                return 0.0
            if vel > 0 and pos > hi - margin:
                return vel * clamp((hi - pos) / margin, 0.0, 1.0)
            if vel < 0 and pos < lo + margin:
                return vel * clamp((pos - lo) / margin, 0.0, 1.0)
            return vel

        vj1_d = soft_brake(vj1_d, j1_d, J1_MIN_DEG, J1_MAX_DEG)
        vj2_d = soft_brake(vj2_d, j2_d, J2_MIN_DEG, J2_MAX_DEG)
        vz_mm = soft_brake(vz_mm, z_mm, Z_MIN_MM, Z_MAX_MM)

        # Lookahead tower collision check (0.1 s ahead)
        ok, _ = is_pose_safe(j1_d + vj1_d * 0.08, j2_d + vj2_d * 0.08, clamp(z_mm + vz_mm * 0.08, Z_MIN_MM, Z_MAX_MM))
        if not ok:
            vj1_d = vj2_d = 0.0

        self.j1_motor.setPosition(float("inf"))
        self.j1_motor.setVelocity(math.radians(vj1_d))
        self.j2_motor.setPosition(float("inf"))
        self.j2_motor.setVelocity(math.radians(vj2_d))
        self.z_motor.setPosition(float("inf"))
        self.z_motor.setVelocity(vz_mm / 1000.0)

        if self.jog_cmd.get("wrist_lock"):
            yaw = float(self.jog_cmd.get("yaw_deg", 0.0))
            self.wrist_motor.setPosition(math.radians(clamp(yaw - (j1_d + j2_d), WRIST_MIN_DEG, WRIST_MAX_DEG)))

    def _handle_request(self, req):
        cmd = str(req.get("cmd", "")).upper()
        try:
            if cmd == "STATUS":
                return {"ok": True, **self._read_deg_mm()}

            if cmd == "STOP":
                self.traj = None
                self.jog_cmd = None
                self.pp_plan = None
                self._hold_current_pose()
                self.state = "IDLE"
                return {"ok": True, "msg": "Stopped", **self._read_deg_mm()}

            if cmd == "HOME":
                self._start_homing()
                return {"ok": True, "msg": "Homing started"}

            if cmd == "WRIST":
                deg = clamp(req.get("deg", 0.0), WRIST_MIN_DEG, WRIST_MAX_DEG)
                self.wrist_motor.setVelocity(self.wrist_motor.getMaxVelocity())
                self.wrist_motor.setPosition(math.radians(deg))
                return {"ok": True, "msg": f"Wrist -> {deg:.1f} deg"}

            if cmd == "GRIPPER":
                deg = clamp(req.get("deg", 0.0), GRIPPER_MIN_DEG, GRIPPER_MAX_DEG)
                self._set_gripper_deg(deg)
                return {"ok": True, "msg": f"Gripper -> {deg:.1f} deg"}

            if cmd == "MOVE_JOINT":
                j1 = float(req.get("j1_deg", math.degrees(self.j1_sensor.getValue())))
                j2 = float(req.get("j2_deg", math.degrees(self.j2_sensor.getValue())))
                z = float(req.get("z_mm", self.z_sensor.getValue() * 1000.0))
                self._start_ptp(
                    j1, j2, z,
                    speed_scale=req.get("speed_scale", 1.0),
                    wrist_lock=req.get("wrist_lock", False),
                    yaw_deg=req.get("yaw_deg", 0.0),
                )
                return {"ok": True, "msg": f"MOVE_JOINT -> ({j1:.1f}, {j2:.1f}, {z:.1f})"}

            if cmd == "MOVE_PTP":
                x = float(req["x_mm"])
                y = float(req["y_mm"])
                z = float(req.get("z_mm", self.z_sensor.getValue() * 1000.0))
                j1, j2, z = solve_smart_ik(
                    x, y, z,
                    math.degrees(self.j1_sensor.getValue()),
                    math.degrees(self.j2_sensor.getValue()),
                    elbow=req.get("elbow", "auto"),
                )
                self._start_ptp(
                    j1, j2, z,
                    speed_scale=req.get("speed_scale", 1.0),
                    wrist_lock=req.get("wrist_lock", False),
                    yaw_deg=req.get("yaw_deg", 0.0),
                )
                return {"ok": True, "msg": f"MOVE_PTP -> ({x:.1f}, {y:.1f}, {z:.1f}) [J1={j1:.1f}, J2={j2:.1f}]"}

            if cmd == "MOVE_LINE":
                x = float(req["x_mm"])
                y = float(req["y_mm"])
                z = float(req.get("z_mm", self.z_sensor.getValue() * 1000.0))
                self._start_line(
                    x, y, z,
                    elbow=req.get("elbow", "auto"),
                    speed_scale=req.get("speed_scale", 1.0),
                    wrist_lock=req.get("wrist_lock", True),
                    yaw_deg=req.get("yaw_deg", 0.0),
                )
                return {"ok": True, "msg": f"MOVE_LINE -> ({x:.1f}, {y:.1f}, {z:.1f})"}

            if cmd == "JOG_JOINT":
                self.traj = None
                self.pp_plan = None
                self.jog_cmd = {
                    "kind": "JOINT",
                    "vj1_dps": float(req.get("vj1_dps", 0.0)),
                    "vj2_dps": float(req.get("vj2_dps", 0.0)),
                    "vz_mms": float(req.get("vz_mms", 0.0)),
                    "wrist_lock": bool(req.get("wrist_lock", False)),
                    "yaw_deg": float(req.get("yaw_deg", 0.0)),
                }
                if all(abs(self.jog_cmd[k]) < 1e-6 for k in ("vj1_dps", "vj2_dps", "vz_mms")):
                    self.jog_cmd = None
                    self._hold_current_pose()
                    self.state = "IDLE"
                else:
                    self.state = "JOGGING"
                return {"ok": True, "state": self.state}

            if cmd == "JOG_CART":
                self.traj = None
                self.pp_plan = None
                self.jog_cmd = {
                    "kind": "CART",
                    "vx_mms": float(req.get("vx_mms", 0.0)),
                    "vy_mms": float(req.get("vy_mms", 0.0)),
                    "vz_mms": float(req.get("vz_mms", 0.0)),
                    "wrist_lock": bool(req.get("wrist_lock", True)),
                    "yaw_deg": float(req.get("yaw_deg", 0.0)),
                }
                if all(abs(self.jog_cmd[k]) < 1e-6 for k in ("vx_mms", "vy_mms", "vz_mms")):
                    self.jog_cmd = None
                    self._hold_current_pose()
                    self.state = "IDLE"
                else:
                    self.state = "JOGGING"
                return {"ok": True, "state": self.state}

            if cmd == "PICK_PLACE":
                self._start_pick_place(
                    req["pick"],
                    req["place"],
                    safe_z_mm=req.get("safe_z_mm", 185.0),
                    wrist_lock=req.get("wrist_lock", True),
                    yaw_deg=req.get("yaw_deg", 0.0),
                )
                return {"ok": True, "msg": "PICK_PLACE started"}

            return {"ok": False, "error": f"Unknown command '{cmd}'"}
        except Exception as exc:
            self.last_error = str(exc)
            return {"ok": False, "error": str(exc)}

    def _step_trajectory(self, now):
        tr = self.traj
        u = clamp((now - tr["t0"]) / tr["dur"], 0.0, 1.0)
        s = s_curve_s(u)

        if tr["mode"] == "PTP":
            j1_0, j2_0, z_0 = tr["start"]
            j1_1, j2_1, z_1 = tr["end"]
            j1 = j1_0 + (j1_1 - j1_0) * s
            j2 = j2_0 + (j2_1 - j2_0) * s
            z = z_0 + (z_1 - z_0) * s
        else:
            wps = tr["waypoints"]
            f_idx = s * (len(wps) - 1)
            i0 = int(math.floor(f_idx))
            i1 = min(len(wps) - 1, i0 + 1)
            frac = f_idx - i0
            j1 = wps[i0][0] + (wps[i1][0] - wps[i0][0]) * frac
            j2 = wps[i0][1] + (wps[i1][1] - wps[i0][1]) * frac
            z = wps[i0][2] + (wps[i1][2] - wps[i0][2]) * frac

        wrist_deg = (tr["yaw_deg"] - (j1 + j2)) if tr["wrist_lock"] else None
        self._set_joint_pos_deg_mm(j1, j2, z, wrist_deg=wrist_deg)

        if u >= 1.0:
            # Wait briefly until settled at final joint target
            if tr["mode"] == "PTP":
                tj1, tj2, tz = tr["end"]
            else:
                tj1, tj2, tz = tr["waypoints"][-1]
            ej1 = abs(math.degrees(self.j1_sensor.getValue()) - tj1)
            ej2 = abs(math.degrees(self.j2_sensor.getValue()) - tj2)
            ez = abs(self.z_sensor.getValue() * 1000.0 - tz)
            if (ej1 < 1.2 and ej2 < 1.2 and ez < 1.5) or (now - tr["t0"] > tr["dur"] + 2.0):
                self.traj = None
                return True
        return False

    def run(self):
        while self.robot.step(self.ts) != -1:
            now = self.robot.getTime()

            for conn, req in self.server.poll():
                resp = self._handle_request(req)
                self.server.send(conn, resp)

            if self.state == "HOMING":
                st = self.homing_axes[self.homing_idx].update(now)
                if st == "FAIL":
                    self.last_error = self.homing_axes[self.homing_idx].error_msg
                    self.state = "FAULT"
                    print(f"[SCARA] HOMING FAULT: {self.last_error}", flush=True)
                elif st == "DONE":
                    self.homing_idx += 1
                    if self.homing_idx < len(self.homing_axes):
                        self.homing_axes[self.homing_idx].start(now)
                    else:
                        self.homed = True
                        self.home_refs = {
                            "z_mm": round(self.homing_axes[0].home_pos * 1000.0, 2),
                            "j2_deg": round(math.degrees(self.homing_axes[1].home_pos), 2),
                            "j1_deg": round(math.degrees(self.homing_axes[2].home_pos), 2),
                        }
                        self.state = "IDLE"
                        print(f"[SCARA] HOMED & HOLDING AT ZEROS: {self.home_refs}", flush=True)

            elif self.state in ("MOVING_PTP", "MOVING_LINE"):
                if self._step_trajectory(now):
                    self.state = "IDLE"

            elif self.state == "JOGGING" and self.jog_cmd is not None:
                self._apply_jog()

            elif self.state == "PICK_PLACE":
                if self.traj is not None:
                    if self._step_trajectory(now):
                        self._advance_pick_place()
                elif self.pp_ctx and self.pp_ctx.get("wait_until") is not None:
                    if now >= self.pp_ctx["wait_until"]:
                        self.pp_ctx["wait_until"] = None
                        self._advance_pick_place()


def main():
    ScaraMotionController().run()


if __name__ == "__main__":
    main()
