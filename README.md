# SCARA Robot — ROS 2 Jazzy, Webots R2025a Simulation & SolidWorks CAD

Complete open-source workspace for a 4-DOF belt-driven SCARA robot with a 3-rod leadscrew Z-axis, ESP32-WROOM-32 + CNC Shield V3 controller, ROS 2 Jazzy interface, parametric Webots R2025a 3D simulation, and a custom SolidWorks Rack-and-Pinion Parallel Gripper.

## Repository Structure

- **`SCARA_WorkSpace/`**: ROS 2 Jazzy packages (`scara_cfg_bridge` PyQt GUI, hand-vision control, kinematics, parameter bridge) and ESP32 Arduino firmware (`src/firmware/`).
- **`webots_sim/`**: Parametric Webots R2025a 3D simulation:
  - `dimensions.json`: All mechanical dimensions in millimeters.
  - `scripts/generate_scara_proto.py`: Generates `protos/ScaraRobot.proto` from `dimensions.json`.
  - `worlds/scara_world.wbt`: Simulation world with workbench, NEMA-17 belt drives, 3-rod leadscrew Z-tower, ESP32 + CNC Shield V3 electronics deck, and wrist/gripper.
- **`gripper_cad_v2/`**: Upgraded Rack-and-Pinion Linear Parallel-Jaw Gripper (V2):
  - `solidworks_macros/Build_SCARA_Parallel_Gripper.bas`: SolidWorks VBA macro that generates all 5 `.SLDPRT` files.
  - `scripts/generate_gripper_stl.py`: Python binary STL generator.
  - `stl/`: Ready-to-print `.stl` files and full assembly preview.
