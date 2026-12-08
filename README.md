# Final Project: Cookie Cake Decorating

ECE 383 / ME 555: Introduction to Robotics and Automation (Fall 2026)

A Kinova Gen3 Lite decorates cookie cakes with a custom, stepper-driven frosting dispenser. An overhead Intel RealSense D435i locates the cake, and ROS 2 Jazzy connects the OpenCV detector, MoveIt motion planner, and drawing program. The robot can draw a circle, star, or smiley. This repository also includes a Gazebo simulation of the arm and dispenser.

## Run the project

| Guide | Use it to |
| --- | --- |
| [Physical Kinova instructions](docs/physical_kinova_instructions.md) | Measure the camera and tool, set up the Arduino, inspect a detection, and run the real arm with or without frosting. |
| [Simulation instructions](docs/simulation_instructions.md) | Plan and execute a design in Gazebo, view simulated frosting in RViz, and test the detector with a synthetic camera. |

## Overview of System Functionality

1. **Locate the cake.** OpenCV fits a circle or rectangle to the color image. Using aligned depth and the camera-to-base transform, the detector publishes the cake center and either a radius or four corners in meters relative to the robot base (`base_link`). The planner reads `/cake_detection/result`; the operator can inspect the outline on `/cake_detection/preview`.
2. **Fit the design.** The drawing program captures one valid detection per session. It centers the selected design on the cake and scales it to fit within a circular drawing area. The inset leaves a margin to the nearest cake edge, including on rectangular cakes.
3. **Trace and dispense.** The design becomes a series of nozzle-tip positions. MoveIt accounts for the mounted nozzle’s offset when planning arm motion. On the physical robot, the drawing program commands the Arduino to extrude during strokes and stop before lifting or traveling between them. In simulation, dispenser motion drives a flow estimate and RViz displays the resulting bead.

## Repository map

The four ROS packages live in `ros2_ws/src/`. Both run guides use the course’s Kinova Docker image.

| Location | Contents |
| --- | --- |
| [project_cameras](ros2_ws/src/project_cameras/) | Camera launch files, mounting transforms, and color/depth utilities |
| [cake_moveit](ros2_ws/src/cake_moveit/) | Detector, design geometry, arm and gripper control, hardware profiles, and Arduino firmware |
| [cake_dispenser_description](ros2_ws/src/cake_dispenser_description/) | Dispenser CAD meshes, robot model, nozzle frame, and simulation controller configuration |
| [cake_dispenser_control](ros2_ws/src/cake_dispenser_control/) | Gazebo and MoveIt launch files, synthetic camera, dispenser and frosting models, and simulation demos |
| [tests](tests/) | Tests for design geometry, tool transforms, drawing execution, and dispenser control |
| [docs](docs/) | Operating guides, integration notes, and example detection images |
