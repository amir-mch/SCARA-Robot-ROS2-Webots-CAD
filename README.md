# SCARA Robot — ROS 2 Jazzy & Webots R2025a Simulation

Complete open-source workspace for a 4-DOF belt-driven SCARA robot with a 3-rod leadscrew Z-axis, ESP32-WROOM-32 + CNC Shield V3 controller, ROS 2 Jazzy interface, and parametric Webots R2025a 3D simulation.

## Repository Structure

- **`SCARA_WorkSpace/`**: ROS 2 Jazzy packages (`scara_cfg_bridge` PyQt GUI, hand-vision control, kinematics, parameter bridge) and ESP32 Arduino firmware (`src/firmware/`).
- **`webots_sim/`**: Parametric Webots R2025a 3D simulation:
  - `dimensions.json`: All mechanical dimensions in millimeters.
  - `scripts/generate_scara_proto.py`: Generates `protos/ScaraRobot.proto` from `dimensions.json`.
  - `worlds/scara_world.wbt`: Simulation world with workbench, NEMA-17 belt drives, 3-rod leadscrew Z-tower, ESP32 + CNC Shield V3 electronics deck, and wrist/gripper.
