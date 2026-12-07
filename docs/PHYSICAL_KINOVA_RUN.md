# Physical Kinova cake-decorating run

This path uses the course's `kinova-moveit` hardware stack, one initial D435i
detection, the standard MoveIt `end_effector_link`, and the serial Arduino
dispenser. The drawing node converts every desired nozzle pose through the full
fixed dispenser transform before asking MoveIt to plan. It does not require a
ROS RPM subscriber.

## Values that must be measured

Do not use placeholder transforms for a contact-height run. Measure and update:

- Camera pose relative to `base_link`: `camera_x`, `camera_y`, `camera_z`,
  `camera_roll`, `camera_pitch`, and `camera_yaw`.
- Dispenser pose relative to `end_effector_link`: `dispenser_xyz` and
  `dispenser_rpy` in both `config/hardware*.yaml` files.
- Nozzle-tip position relative to the dispenser: `nozzle_xyz` in those files.
- The matching dispenser values in `launch/hardware_vision.launch.py`; those TFs
  are for inspection, while the YAML values control motion.
- Tabletop Z relative to `base_link` and actual cake height.

The saved dispenser transform is the current CAD estimate, not a physical
calibration. Check the camera transform by comparing a detected point with a
measured point in `base_link`. Check the tool transform with a removable pointer
before installing icing.

## One-time Arduino setup

Upload `ros2_ws/src/cake_moveit/firmware/icing_stepper/icing_stepper.ino`. Close
the Arduino Serial Monitor afterward. This firmware makes no movement at boot,
accepts `HELLO`, `RATE`, `ON`, `OFF`, and `PING`, stops after 750 ms without a
heartbeat, and enforces 52 mm cumulative forward travel. Establish the physical
plunger start before every board reset; its travel counter is RAM-only.

`plunger_speed_mm_s` in `hardware.yaml` defaults to 0.25 mm/s and is sent with a
`RATE` command. Calibrate it with icing before a full design. The accepted range
is 0.05--5.0 mm/s. Lower rates consume the 52 mm travel more slowly.

## Host and container

Follow the course's Kinova and RealSense host setup first. On the lab computer,
verify the arm is reachable and the camera is USB 3:

```bash
ping -c 2 192.168.1.10
lsusb | grep 8086
lsusb -t
```

Start one Kinova container with access to the dynamically created RealSense
devices and the Arduino serial device:

```bash
xhost +local:docker
docker run --rm -it --name kinova --net=host --gpus all \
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

If the host has no NVIDIA runtime, omit `--gpus all`. Inside the container:

```bash
cd /root/workspaces/cake-robot/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to cake_dispenser_control
source install/setup.bash
ros2 pkg prefix realsense2_camera
rs-enumerate-devices -s
ls -l /dev/ttyACM0
```

If `realsense2_camera` is absent, install it inside this disposable container:

```bash
apt-get update
apt-get install -y ros-jazzy-realsense2-camera
```

## Run

Use the Kinova web interface to put the arm in **Home**, verify a green status,
make sure the gripper is open, close the web interface, and keep the E-stop in
reach. Do not insert the dispenser yet. The drawing node first moves to its
configured retract pose without commanding the gripper. It then prints a prompt;
place the dispenser between the fingers and type `ready`. Only then does it close
the gripper. It leaves the position controller holding the dispenser. A grip
failure ends the command before cake motion or extrusion.

Terminal 1 inside the container:

```bash
source /root/workspaces/cake-robot/ros2_ws/install/setup.bash
kinova-moveit
```

Do not also run `kinova-driver`; `kinova-moveit` already starts the Kortex driver,
controllers, MoveIt, and RViz.

Terminal 2, replacing all six calibrated camera values:

```bash
source /root/workspaces/cake-robot/ros2_ws/install/setup.bash
ros2 launch cake_moveit hardware_vision.launch.py \
  camera_x:=0.0 camera_y:=0.0 camera_z:=0.0 \
  camera_roll:=0.0 camera_pitch:=0.0 camera_yaw:=0.0
```

Terminal 3, verify that the result is recent and `geometry_valid` is true:

```bash
source /root/workspaces/cake-robot/ros2_ws/install/setup.bash
ros2 topic echo /cake_detection/result --once
ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame
ros2 run tf2_ros tf2_echo base_link dispenser_nozzle_tip
```

First execute the path 100 mm above the detected surface with no motor commands:

```bash
ros2 run cake_moveit draw_design --source cv --ros-args \
  --params-file "$(ros2 pkg prefix --share cake_moveit)/config/hardware_dry_run.yaml"
```

Enter `1`, `2`, or `3`; enter `n` to finish. The node captures one fresh cake
detection at startup and uses it throughout the session. Before requesting that
detection, it uses a free-space joint plan to
`camera_clear_joint_positions`. The six values are joint 1 through joint 6 in
radians. The default is the course Gen3 Lite retract pose
`[-0.0527, 0.3669, 2.59, -1.5359, -0.6988, -1.5189]`; joint 3 is 2.59 rad
(148.4 degrees). Verify it in RViz and the elevated dry run. After each design,
the arm returns to this same retract pose and waits for the next CLI selection.
The retract-to-design transfer also uses a free-space plan; Cartesian motion is
reserved for the vertical descent, drawing stroke, and lift.

The vector above came from the course Gen3 Lite code. Kinova's public ROS model
defines joint limits but does not define the web interface's saved Retract pose.
To make this repository exactly match a particular lab arm, command **Retract**
from that arm's web interface, record `joint_1` through `joint_6` from
`/joint_states`, in that order, and replace `camera_clear_joint_positions` in
both hardware YAML files. The YAML values are radians; `/joint_states` also uses
radians.

`planning_attempts` controls how many times the drawing node asks MoveIt to plan
each approach, descent, stroke, lift, and return. Both hardware profiles use
five attempts. A failed attempt does not move the arm or turn on icing; icing is
enabled only after a complete Cartesian stroke has been planned.

The gripper settings are also in both hardware YAML files. Position `0.0` is
open and `0.8` is the requested close position. `gripper_max_effort` is the
controller's effort limit and defaults to `30.0`; reduce it if the dispenser can
be crushed or increase it only after checking the mount. A successful stall on
the dispenser counts as a secure grip. The controller continues holding after
the drawing command exits; release it deliberately from the Kinova interface.

After the elevated run and tool/camera checks succeed, establish the plunger
start, install the icing, and run at the detected surface:

```bash
ros2 run cake_moveit draw_design --source cv --ros-args \
  --params-file "$(ros2 pkg prefix --share cake_moveit)/config/hardware.yaml"
```

The node sends `ON` only after a stroke goal is accepted and fresh arm joint
movement is observed. This is not a hardware-synchronized trigger; calibrate the
initial gap and extrusion delay. It sends `OFF` before every lift,
transfer, return, error, and normal shutdown. `Ctrl+C` requests OFF and cancels an active stroke. A return is requested only
after a successful OFF and confirmed terminal execution, with no uncertain
approach motion or latched motor fault. The Arduino watchdog is the
independent fallback if communication stops.

## What is and is not modeled

The detector publishes the cake center, top Z, and radius in `base_link`. The
drawing node subtracts the configured inset and creates matching MoveIt table and
cake collision objects. The standard Kinova model has no dispenser mesh. This drawing program attaches
a calibrated-pose CAD bounding box for the fixed dispenser after gripping. Motion
uses the full rigid transform. The box is conservative; use the elevated test to
verify tool calibration and body clearance. The attachment remains in the scene
while the gripper holds the tool; update/remove it when removing the real tool. The physical arm, camera
transform, tool transform, icing flow, and remaining syringe volume cannot be
validated by repository tests.

Stop the drawing command first, then vision, then `kinova-moveit`. Use the E-stop
immediately if observed motion differs from RViz or approaches an obstacle.
