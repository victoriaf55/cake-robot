# Run the physical Kinova Gen3 Lite

Use this guide to draw on a cookie cake with the overhead D435i, the physical arm, and the Arduino-driven frosting dispenser. The five terminals below share one Docker container.

## Measure the setup

Positions are in meters and angles are in radians. Record the measurements before building the workspace. Update both motion profiles if the tool or table changes. [Frosting profile](../ros2_ws/src/cake_moveit/config/hardware.yaml) · [Dry-run profile](../ros2_ws/src/cake_moveit/config/hardware_dry_run.yaml)

| Measurement | Where it is used |
| --- | --- |
| Camera body (`camera_link`) relative to the robot base (`base_link`) | Terminal 1 sets `x`, `y`, `z`, `roll`, `pitch`, and `yaw`. The documented mount is 0.4445 m (17.5 in) forward, centered left to right, with roll 0, pitch +1.5708 (looking down), and yaw −1.5708. Measure the height above the base origin and enter it at launch. |
| Dispenser body relative to `end_effector_link` | Set `dispenser_xyz` and `dispenser_rpy` in both profiles. The saved CAD estimate is `[0.080, 0, 0.130]` m and `[0, −1.5708, 0]` rad. |
| Nozzle tip relative to the dispenser body | Set `nozzle_xyz` in both profiles. The saved estimate is `[0.00525, 0, 0]` m. Verify the assembled tool with a removable pointer before installing icing. |
| Tabletop height relative to `base_link` and cake thickness | Record `tabletop_z` and `cake_height` in both profiles. With `--source cv`, the program calculates the working cake height from the detected top Z minus `tabletop_z`. Compare this result with the measured thickness. |

The YAML tool offsets control motion. If you use the alternative combined vision launch for TF inspection, keep its dispenser and nozzle transforms consistent with those offsets. The five-terminal procedure below starts the camera and detector separately. [Combined vision launch](../ros2_ws/src/cake_moveit/launch/hardware_vision.launch.py)

## Set up the Arduino dispenser

1. Place the plunger at its verified physical start. Upload the [icing stepper firmware](../ros2_ws/src/cake_moveit/firmware/icing_stepper/icing_stepper.ino) to the Arduino once, then close the Arduino Serial Monitor so the drawing program can open the port.
2. Before each board reset or power cycle, re-establish the plunger start. The firmware counts forward steps in RAM, starts with the motor stopped, and enforces **68 mm of cumulative forward travel**. A reset clears the counter while the physical plunger stays where it is.
3. Connect the board by USB. The frosting profile uses `/dev/ttyACM0` and sets `plunger_speed_mm_s` to **1.5 mm/s**. Calibrate the rate with your icing before a full design. The firmware accepts **0.05–5.0 mm/s**.

The drawing program handles the serial protocol at 115200 baud. `HELLO` establishes communication, `RATE` sets plunger speed, `ON` and `OFF` control extrusion, and `PING` maintains the heartbeat. While dispensing, the firmware stops the motor after 750 ms without renewed contact.

## 1. Start Docker on the VM

Pull the course image once per machine.

```bash
docker pull ghcr.io/mems-intro-to-robotics/mems-robotics-toolkit:kinova-jazzy-latest
```

At the start of each session, run the following in a **VM terminal**. The command mounts the VM’s `~/workspaces` directory and gives the container access to the camera and Arduino.

```bash
xhost +local:docker
docker run --rm -it --name cake --net=host --gpus all \
  -e DISPLAY="$DISPLAY" \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v "$HOME/workspaces:/root/workspaces" \
  -v /dev:/dev \
  --device-cgroup-rule "c 81:* rmw" \
  --device-cgroup-rule "c 166:* rmw" \
  --device-cgroup-rule "c 189:* rmw" \
  ghcr.io/mems-intro-to-robotics/mems-robotics-toolkit:kinova-jazzy-latest
```

## 2. Install the camera driver and build inside the container

These commands assume the repository is at `~/workspaces/cake-robot` on the VM. Substitute your checkout’s directory name if it differs. The `--rm` flag removes the container on exit, so repeat the driver installation in each new container.

```bash
apt-get update && apt-get install -y ros-jazzy-realsense2-camera
source /opt/ros/jazzy/setup.bash
cd ~/workspaces/cake-robot/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Use five terminal panes for the run. The original container shell can serve as Terminal 1. In each additional **VM pane**, enter the same running container.

```bash
docker exec -it cake bash
```

In each new **container shell**, load ROS and the built workspace.

```bash
source /opt/ros/jazzy/setup.bash
source ~/workspaces/cake-robot/ros2_ws/install/setup.bash
```

## 3. Start the camera and detector

### Terminal 1 — RealSense camera

Measure the height of the camera’s `camera_link` origin above the robot’s `base_link` origin. Enter it **in meters** when prompted. The remaining pose values below correspond to the mount described above.

```bash
read -rp "Measured camera height above base_link (meters): " camera_z
ros2 launch project_cameras realsense.launch.py \
  model:=d435i parent_frame:=base_link \
  x:=0.4445 y:=0.0 z:="${camera_z:?Enter the measured height in meters}" \
  roll:=0.0 pitch:=1.5708 yaw:=-1.5708
```

### Terminal 2 — Cake detection

```bash
ros2 run cake_moveit detect_cake
```

### Terminal 3 — Image viewer

Open the detection preview and check that the fitted outline follows the cake edge.

```bash
ros2 run rqt_image_view rqt_image_view /cake_detection/preview
```

To see the raw camera image, select `/camera/color/image_raw` in the viewer or launch it directly.

```bash
ros2 run rqt_image_view rqt_image_view /camera/color/image_raw
```

### Optional terminal — Inspect the detection result

In another sourced container shell, print one complete detection. For continuous output, use `ros2 topic echo /cake_detection/result`.

```bash
ros2 topic echo /cake_detection/result --once --full-length
```

Before drawing, check that `geometry_valid` is `true`, `frame_id` is `base_link`, and `units` is `m`. Compare `center_base_m`, including the cake-top height, with the physical setup. A circle includes `radius_m`. A rectangle includes four points in `corners_base_m`.

## 4. Start the arm and draw

### Terminal 4 — Kinova driver and MoveIt

Start with the arm in Home, the gripper open, and the dispenser outside the gripper. Keep the E-stop within reach. Check that `ROBOT_IP` is set to the physical arm’s IP address in this shell. Then run the course alias.

```bash
kinova-moveit
```

The alias starts the Kortex driver, controllers, MoveIt, and RViz. If the alias is unavailable, use its underlying command.

```bash
ros2 launch kinova_gen3_lite_moveit_config robot.launch.py robot_ip:="${ROBOT_IP:?Set ROBOT_IP to the arm IP address}"
```

### Terminal 5 — Draw a design

Choose **one** command below. Both move the physical arm and close the gripper. The arm can move to its retract pose before the design menu appears.

**Without frosting.** The dry-run profile disables physical extrusion. Its saved `dry_run_offset_m` is `0.0`, so it follows the normal drawing height. The command below explicitly raises the path by 10 cm for a first pass. Omit the last parameter to trace at the normal height with the motor off.

```bash
ros2 run cake_moveit draw_design --source cv --ros-args \
  --params-file "$(ros2 pkg prefix --share cake_moveit)/config/hardware_dry_run.yaml" \
  -p inset:=0.03 -p dry_run_offset_m:=0.10
```

**With frosting.** After verifying the elevated path and tool offsets, load the icing and confirm the plunger start position. If your Arduino uses a different serial port, append `-p serial_port:=/dev/your_device` with the actual path.

```bash
ros2 run cake_moveit draw_design --source cv --ros-args \
  --params-file "$(ros2 pkg prefix --share cake_moveit)/config/hardware.yaml" \
  -p inset:=0.03
```

The `inset` sets the horizontal edge margin in meters. With `0.03`, the largest design radius ends 3 cm inside the nearest cake edge. On a rectangle, the planner uses the distance from the center to the nearest side.

1. The arm moves to its camera-clear retract pose. Wait for the terminal prompt, place the dispenser between the open fingers, clear your hands, and type `ready` to close the gripper.
2. The program captures one fresh detection for the session. Keep the cake in that position. If it moves, end the session and restart the drawing program to capture its new location.
3. At the design prompt, enter `1` for circle, `2` for star, or `3` for smiley. After a design finishes, choose another or enter `n` to exit.

## 5. Shut down

Exit the drawing program first and allow any return motion to finish. The gripper continues to hold the dispenser. Support it before opening the gripper. Stop the viewer, detector, camera, and arm launch with Ctrl+C in their panes, then exit the original container shell.
