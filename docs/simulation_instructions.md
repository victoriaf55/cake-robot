# Run the cake-decorating simulation

Use two terminals in the same course container. Terminal 1 runs Gazebo, MoveIt, RViz, and the simulated dispenser. Terminal 2 requests a drawing. The default run uses a known cake position. The optional camera run uses synthetic color and depth images with the project’s OpenCV detector.

## 1. Start the container on the VM

Place the repository at `~/workspaces/cake-robot`, or substitute your checkout’s directory name below. Run `docker ps -a` in a **VM terminal**. If `cake_robot` is running, enter it with `docker exec -it cake_robot bash`. If it exists but is stopped, use `docker start -ai cake_robot`. To create it for the first time, run the following.

```bash
xhost +local:docker
docker run --rm -it --name cake_robot --net=host --gpus all \
  -e DISPLAY="$DISPLAY" \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v "$HOME/workspaces:/root/workspaces" \
  ghcr.io/mems-intro-to-robotics/mems-robotics-toolkit:kinova-jazzy-latest
```

The image supplies Kinova, Gazebo, MoveIt, and pymoveit2. Run one arm stack at a time and keep the original container shell open throughout the session.

## 2. Build and launch in Terminal 1

Inside the **container**, build the simulation package and its workspace dependencies.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/workspaces/cake-robot/ros2_ws
colcon build --symlink-install --packages-up-to cake_dispenser_control
source install/setup.bash
```

Choose one launch command.

| Cake geometry | Terminal 1 command |
| --- | --- |
| Configured cake position and size | `ros2 launch cake_dispenser_control simulation.launch.py` |
| Camera-based detection | `ros2 launch cake_dispenser_control simulation.launch.py cv:=true` |

Wait for the four controllers to activate, MoveIt to report `You can start planning now!`, and the scene spawner to report `Gazebo cake/table visuals created`. The spawner then exits normally. The arm starts idle. Gazebo shows the arm, cake, and platform. RViz shows the planning scene and the frosting as it is deposited.

## 3. Plan and draw in Terminal 2

Open a **second VM terminal** and enter the running container.

```bash
docker exec -it cake_robot bash
```

In the new **container shell**, load the workspace.

```bash
source /opt/ros/jazzy/setup.bash
source ~/workspaces/cake-robot/ros2_ws/install/setup.bash
```

### Use configured cake geometry

First plan the default circle. When that command finishes, run the second command to move the simulated arm and dispense frosting.

```bash
ros2 launch cake_dispenser_control demo.launch.py
ros2 launch cake_dispenser_control demo.launch.py execute:=true dispense:=true
```

The default circle is **284.8 mm across** on a **304.8 mm cake**, leaving a 10 mm edge margin. The cake center is at X = 0.60 m and Y = 0 in `base_link`. The nozzle draws 2 mm above the cake, at Z = 21.9 mm, with a target bead diameter of 2.5 mm. The original run took about 89 seconds of simulation time. Wall-clock time depends on the VM.

Add `design:=star` or `design:=smiley` to either launch command to change the design. Only the small versions of those designs were reported as tested, so plan a full-size version before executing it. The runner prepares a downward-facing nozzle pose and returns to its drawing home pose afterward. To check only the starting pose, run `ros2 launch cake_dispenser_control demo.launch.py action:=prepare`.

### Use camera-based geometry

If Terminal 1 was launched with `cv:=true`, inspect a detection and then tell the demo to use it.

```bash
ros2 topic echo /cake_detection/result --once --full-length
ros2 launch cake_dispenser_control demo.launch.py \
  geometry_source:=cv execute:=true dispense:=true
```

Look for `geometry_valid` set to `true`, coordinates in `base_link`, and units of meters. The drawing program uses the detected center, cake-top height, and usable radius after a 10 mm inset. This mode exercises segmentation, aligned-depth projection, and coordinate transforms. The synthetic camera generates a repeatable scene with idealized lighting and depth.

### Select several designs interactively

For an interactive prompt, run the demo directly in Terminal 2. Enter `1` for circle, `2` for star, `3` for smiley, or `n` to exit. Add `-p geometry_source:=cv` for the camera-based run. It uses one detection for the session, so successive drawings share the same placement.

```bash
ros2 run cake_dispenser_control draw_demo --ros-args \
  --params-file "$(ros2 pkg prefix --share cake_dispenser_control)/config/demo.yaml" \
  -p interactive:=true -p execute:=true -p dispense:=true
```

### Test the physical robot’s drawing program in simulation

The preceding examples use `draw_demo`. To exercise the same `draw_design` program used on the physical robot, keep Terminal 1 running and use this alternative command in Terminal 2. It executes a small, 40 mm diameter circle with the simulated dispenser.

```bash
ros2 launch cake_dispenser_control team_drawing.launch.py
```

See the [team drawing integration notes](TEAM_INTEGRATION_UPDATE.md) for additional test cases.

## 4. Reset and shut down

A full default circle uses about **43.9 mm of the 57 mm simulated plunger stroke**. Clearing the frosting display preserves the plunger position. Restart the simulation to reset both the plunger and the frosting history before another full circle.

Finish or interrupt the drawing command first, then press Ctrl+C in Terminal 1 to stop the simulation. Exit the original container shell last. Docker removes the container on exit, and files in the mounted `~/workspaces` directory persist.

## Interpreting the result

MoveIt checks collisions against the configured scene. The Gazebo cake and table are visuals, and the 3D frosting is rendered in RViz. If you supply detections from a different camera, keep the detected cake aligned with the configured scene objects. Screw lead, usable travel, mounting, inertia, and flow are modeling assumptions. Use physical measurements to evaluate motor force, nozzle clearance, and frosting accuracy. [Dispenser simulation package](../ros2_ws/src/cake_dispenser_control/README.md)
