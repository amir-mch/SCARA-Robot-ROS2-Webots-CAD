#!/usr/bin/env python3
"""
CLI Command Client for the SCARA Webots Motion Controller (127.0.0.1:9876).

Examples:
  ./webots_sim/scripts/scara_cmd.py status
  ./webots_sim/scripts/scara_cmd.py home
  ./webots_sim/scripts/scara_cmd.py ptp 200 0 165
  ./webots_sim/scripts/scara_cmd.py line 140 110 175 --wrist-lock
  ./webots_sim/scripts/scara_cmd.py joint 0 0 165
  ./webots_sim/scripts/scara_cmd.py pick-place 200 0 135 140 120 135
  ./webots_sim/scripts/scara_cmd.py wrist 30
  ./webots_sim/scripts/scara_cmd.py gripper 25
  ./webots_sim/scripts/scara_cmd.py stop
"""

import argparse
import json
import socket
import sys


def send_cmd(payload, host="127.0.0.1", port=9876):
    with socket.create_connection((host, port), timeout=5.0) as s:
        s.sendall((json.dumps(payload) + "\n").encode("utf-8"))
        line = s.makefile("r", encoding="utf-8").readline()
        return json.loads(line)


def main():
    parser = argparse.ArgumentParser(description="Send commands to SCARA Webots motion controller")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9876)
    sub = parser.add_subparsers(dest="action", required=True)

    sub.add_parser("status")
    sub.add_parser("home")
    sub.add_parser("stop")

    p_joint = sub.add_parser("joint")
    p_joint.add_argument("j1_deg", type=float)
    p_joint.add_argument("j2_deg", type=float)
    p_joint.add_argument("z_mm", type=float)
    p_joint.add_argument("--speed", type=float, default=1.0)
    p_joint.add_argument("--wrist-lock", action="store_true")

    p_ptp = sub.add_parser("ptp")
    p_ptp.add_argument("x_mm", type=float)
    p_ptp.add_argument("y_mm", type=float)
    p_ptp.add_argument("z_mm", type=float)
    p_ptp.add_argument("--elbow", choices=["auto", "up", "down"], default="auto")
    p_ptp.add_argument("--speed", type=float, default=1.0)
    p_ptp.add_argument("--wrist-lock", action="store_true")
    p_ptp.add_argument("--yaw", type=float, default=0.0)

    p_line = sub.add_parser("line")
    p_line.add_argument("x_mm", type=float)
    p_line.add_argument("y_mm", type=float)
    p_line.add_argument("z_mm", type=float)
    p_line.add_argument("--elbow", choices=["auto", "up", "down"], default="auto")
    p_line.add_argument("--speed", type=float, default=1.0)
    p_line.add_argument("--no-wrist-lock", action="store_true")
    p_line.add_argument("--yaw", type=float, default=0.0)

    p_pp = sub.add_parser("pick-place")
    p_pp.add_argument("px", type=float)
    p_pp.add_argument("py", type=float)
    p_pp.add_argument("pz", type=float)
    p_pp.add_argument("qx", type=float)
    p_pp.add_argument("qy", type=float)
    p_pp.add_argument("qz", type=float)
    p_pp.add_argument("--safe-z", type=float, default=185.0)

    p_w = sub.add_parser("wrist")
    p_w.add_argument("deg", type=float)

    p_g = sub.add_parser("gripper")
    p_g.add_argument("deg", type=float)

    args = parser.parse_args()
    a = args.action
    if a == "status":
        cmd = {"cmd": "STATUS"}
    elif a == "home":
        cmd = {"cmd": "HOME"}
    elif a == "stop":
        cmd = {"cmd": "STOP"}
    elif a == "joint":
        cmd = {"cmd": "MOVE_JOINT", "j1_deg": args.j1_deg, "j2_deg": args.j2_deg, "z_mm": args.z_mm,
               "speed_scale": args.speed, "wrist_lock": args.wrist_lock}
    elif a == "ptp":
        cmd = {"cmd": "MOVE_PTP", "x_mm": args.x_mm, "y_mm": args.y_mm, "z_mm": args.z_mm,
               "elbow": args.elbow, "speed_scale": args.speed, "wrist_lock": args.wrist_lock, "yaw_deg": args.yaw}
    elif a == "line":
        cmd = {"cmd": "MOVE_LINE", "x_mm": args.x_mm, "y_mm": args.y_mm, "z_mm": args.z_mm,
               "elbow": args.elbow, "speed_scale": args.speed, "wrist_lock": not args.no_wrist_lock, "yaw_deg": args.yaw}
    elif a == "pick-place":
        cmd = {"cmd": "PICK_PLACE", "pick": [args.px, args.py, args.pz],
               "place": [args.qx, args.qy, args.qz], "safe_z_mm": args.safe_z}
    elif a == "wrist":
        cmd = {"cmd": "WRIST", "deg": args.deg}
    elif a == "gripper":
        cmd = {"cmd": "GRIPPER", "deg": args.deg}
    else:
        sys.exit(1)

    resp = send_cmd(cmd, host=args.host, port=args.port)
    print(json.dumps(resp, indent=2))


if __name__ == "__main__":
    main()
