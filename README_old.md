# Final Project: Cookie Cake Decorating

ECE 383 / ME 555: Introduction to Robotics and Automation (Fall 2026)

The project combines cake detection, design generation, arm motion and a
stepper-driven icing dispenser. The dispenser simulation runs on the course
ROS 2 Jazzy / Kinova Gen3 Lite Docker image.

## Project entry points

| Area | Location | Purpose |
| --- | --- | --- |
| Team vision and drawing | [cake_moveit](ros2_ws/src/cake_moveit/README.md) | Cake detection, circle/star/smiley generation, original drawing CLI and serial icing backend |
| Dispenser model | `ros2_ws/src/cake_dispenser_description` | CAD meshes, perpendicular mounting, nozzle frame, plate joint, planning model and controllers |
| Dispenser simulation | [cake_dispenser_control](ros2_ws/src/cake_dispenser_control/README.md) | Motor simulation, flow estimate, command-gated 3D frosting, scene and optional demonstration runner |
| Integration handoff | [Dispenser handoff](docs/DISPENSER_HANDOFF.md) | Topic contracts, frame conventions, contribution boundaries and validation status |
| Physical operation | [Physical Kinova run](docs/PHYSICAL_KINOVA_RUN.md) | Real arm, D435i, calibrated nozzle transform, and serial icing procedure |

The integrated `draw_demo` command reuses the team's `designs.py` waypoint
generator and `/cake_detection/result`. It plans for the actual mounted nozzle,
controls simulated extrusion during strokes, and supports repeated designs.

## Run the configured dispenser demonstration

### Start the course container

On the host VM, first check `docker ps -a`. If `cake_robot` is running, enter it
with `docker exec -it cake_robot bash`. If a stopped container exists, use
`docker start -ai cake_robot`. If no container exists:

```bash
xhost +local:docker
docker run --rm -it --name cake_robot --net=host --gpus all \
  -e DISPLAY=$DISPLAY \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v ~/workspaces:/root/workspaces \
  ghcr.io/mems-intro-to-robotics/mems-robotics-toolkit:kinova-jazzy-latest
```

The course image supplies Kinova, Gazebo, MoveIt and pymoveit2. Do not run a second
container or another arm simulation alongside this one.

### Terminal 1 inside the container

```bash
cd ~/workspaces/cake-robot/ros2_ws
colcon build --symlink-install --packages-up-to cake_dispenser_control
source install/setup.bash
ros2 launch cake_dispenser_control simulation.launch.py
```

Wait for MoveIt to report `You can start planning now!`, the four controllers to
activate, and `Gazebo cake/table visuals created`. The scene spawner then exits
cleanly. RViz loads the robot, frosting, and cake/table displays automatically.
The simulation starts without moving the arm or dispensing frosting.

### Terminal 2 inside the same container

From a new host VM terminal, run `docker exec -it cake_robot bash`, then:

```bash
source ~/workspaces/cake-robot/ros2_ws/install/setup.bash
# Plan the full circle, then execute with simulated dispensing. The draw runner
# automatically prepares the downward nozzle and returns home afterward.
ros2 launch cake_dispenser_control demo.launch.py
ros2 launch cake_dispenser_control demo.launch.py execute:=true dispense:=true

# Interactive overlay mode: enter 1, 2, or 3 repeatedly; enter n to exit.
ros2 launch cake_dispenser_control demo.launch.py \
  interactive:=true execute:=true dispense:=true
```

The circle is 284.8 mm in diameter on a configured 304.8 mm cake, centered at
X=0.60 m. Its nozzle height is 21.9 mm in `base_link`, with a 2 mm surface gap.
The estimated bead diameter is 2.5 mm. The drawing portion previously took about
89 simulation seconds; wall-clock duration depends on VM performance.

The launch defaults to planning only. `execute:=true` permits arm motion;
`dispense:=true` additionally permits frosting during drawing strokes. The runner
first plans the mounted nozzle to a shared downward home pose. Star and smiley
waypoints are available with `design:=star` or `design:=smiley`; only their small
versions have been user-verified so far, so plan full-size variants first.

Use `ros2 run cake_dispenser_control draw_demo` for the registered planning-only
executable, or `prepare_demo` for the starting-pose check. Both use the saved
working defaults; `demo.launch.py` exposes the same configuration explicitly.

## Run with computer vision in simulation

Start the combined simulation with its deterministic overhead RGB-D camera and
the existing `cake_moveit` detector:

```bash
ros2 launch cake_dispenser_control simulation.launch.py cv:=true
```

In the second sourced shell, confirm the detector and draw from its geometry:

```bash
ros2 topic echo /cake_detection/result --once
ros2 launch cake_dispenser_control demo.launch.py geometry_source:=cv \
  interactive:=true execute:=true dispense:=true
```

The draw command waits for a fresh detection, subtracts a 10 mm edge inset, and
scales each normalized design to the resulting radius. It uses the detected
center and cake-top Z for placement. One detection is captured per command, so
several selected designs overlay consistently. The synthetic source exercises
the real image segmentation, aligned depth projection, and TF transform. It is a
deterministic CV integration test rather than a model of lighting, occlusion,
camera noise, or a physical RealSense sensor.

## Important limits

- Screw lead, stroke margin, mounting, inertias and flow calibration remain
  provisional. This simulation is not a prediction of motor force or real icing accuracy.
- The cake and platform are visible in both applications. Gazebo uses visual-only
  static primitives; collision checking remains in MoveIt. The 3D frosting is
  rendered in RViz, not Gazebo.
- Starting a fresh simulation resets virtual plate position and frosting history.
  A full circle consumes about 43.9 mm of the configured 57 mm stroke. Clearing
  frosting only clears the display; it does not refill the virtual dispenser.
- A live camera can publish the same result topic, but the simulated cake visual
  and MoveIt collision object remain at the configured scene position. Keep the
  detected cake consistent with that scene when executing in simulation.

Press Ctrl+C on drawing commands and then on the simulation launch before closing
terminal windows. Keep the original `docker run` terminal open until shutdown;
`--rm` removes the container when it exits. Source files in `~/workspaces` persist.

The current instructions above and the package README supersede the earlier
incremental debugging notes in `docs/BEAD_TIMING_FIX.md`,
`docs/DISPENSER_SIMULATION.md` and `docs/DISPENSING_COMMAND_FIX.md`.

## Reviewed team drawing integration

The main team drawing program now supports the simulated dispenser backend while
preserving the calibrated tool-transform path and full-stroke planner. See
[the update and test steps](docs/TEAM_INTEGRATION_UPDATE.md). The first simulation
test is `ros2 launch cake_dispenser_control team_drawing.launch.py` after the
combined simulator starts. It executes a small circle. Serial hardware profiles
remain separate; use their measured values and elevated test procedure.
