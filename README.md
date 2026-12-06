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

The optional `draw_demo` command reuses the team's `designs.py` waypoint generator.
It is a dispenser demonstration, not a replacement for the team's `draw_design`
entry point. Team files under `cake_moveit` are unchanged by the handoff update.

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
# Plan the verified starting hover, then execute it.
ros2 launch cake_dispenser_control demo.launch.py action:=prepare
ros2 launch cake_dispenser_control demo.launch.py action:=prepare execute:=true
# Plan the full circle, then execute with simulated dispensing.
ros2 launch cake_dispenser_control demo.launch.py
ros2 launch cake_dispenser_control demo.launch.py execute:=true dispense:=true
```

The circle is 284.8 mm in diameter on a configured 304.8 mm cake, centered at
X=0.60 m. Its nozzle height is 21.9 mm in `base_link`, with a 2 mm surface gap.
The estimated bead diameter is 2.5 mm. The drawing portion previously took about
89 simulation seconds; wall-clock duration depends on VM performance.

The launch defaults to planning only. `execute:=true` permits arm motion;
`dispense:=true` additionally permits frosting during drawing strokes. The first
approach requires the prepared downward nozzle orientation. Star and smiley
waypoints are available with `design:=star` or `design:=smiley`; only their small
versions have been user-verified so far, so plan full-size variants first.

Use `ros2 run cake_dispenser_control draw_demo` for the registered planning-only
executable, or `prepare_demo` for the starting-pose check. Both use the saved
working defaults; `demo.launch.py` exposes the same configuration explicitly.

## Important limits

- Screw lead, stroke margin, mounting, inertias and flow calibration remain
  provisional. This simulation is not a prediction of motor force or real icing accuracy.
- The cake and platform are visible in both applications. Gazebo uses visual-only
  static primitives; collision checking remains in MoveIt. The 3D frosting is
  rendered in RViz, not Gazebo.
- Starting a fresh simulation resets virtual plate position and frosting history.
  A full circle consumes about 43.9 mm of the configured 57 mm stroke. Clearing
  frosting only clears the display; it does not refill the virtual dispenser.
- Live camera detections and Arduino serial control are not connected to this
  optional demonstration. See the handoff for the existing team interfaces.

Press Ctrl+C on drawing commands and then on the simulation launch before closing
terminal windows. Keep the original `docker run` terminal open until shutdown;
`--rm` removes the container when it exits. Source files in `~/workspaces` persist.

The current instructions above and the package README supersede the earlier
incremental debugging notes in `docs/BEAD_TIMING_FIX.md`,
`docs/DISPENSER_SIMULATION.md` and `docs/DISPENSING_COMMAND_FIX.md`.
