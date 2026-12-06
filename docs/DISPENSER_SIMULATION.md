# Dispenser flow and 3D frosting preview

This update adds standalone flow estimation and a persistent 3D frosting preview.
It preserves the measured CAD coordinates, perpendicular mount, existing motor node,
and team cake_moveit files. It does not yet connect MoveIt trajectories or Gazebo.

## What is implemented

- Existing ideal motor RPM to screw/plate movement, stroke clamps and command timeout.
- Flow from actual **positive plate displacement**, not commanded RPM or the reported
  velocity (which becomes zero at a limit). Retraction adds no frosting.
- Cumulative volume (m3) and instantaneous rate (m3/s) topics.
- A solid, closed polygonal bead swept along the nozzle TF path. Cross-sectional
  area is interval volume divided by distance, equivalent to Q/v.
- Round profile for the reported round outlet, or an optional generic star profile.
  Nozzle orientation controls profile roll by projecting nozzle X into the plane
  normal to travel, falling back to nozzle Y if necessary. The bead profile is
  perpendicular to the path tangent; it is not a literal oblique nozzle imprint.
- Volume-matched ellipsoidal dots during stationary/very slow dispensing; no Q/0.
- No bridging of travel moves, stale TF, large pose jumps or restarted flow streams.
- Clear service and bounded history. Full visual snapshots restore late RViz views.
- Combined motor/flow/frosting/preview launch and saved RViz configuration.
- Optional synthetic nozzle circle for testing without MoveIt. This DOES NOT move
  the displayed arm and is not evidence of arm planning or execution.

## Assumptions and limits

Motor/screw lead is still an unconfirmed 8 mm/rev, direct 1:1. Stroke is 57 mm.
The mount remains a visual placeholder at XYZ (0.080, 0, 0.130) m and RPY
(0, -pi/2, 0). Nozzle CAD position is (0.00525, 0, 0) m.

The flow gain is **uncalibrated**: effective_area_m2 = 0.0001, or 0.1 mL per mm
of compression. This deliberately adjustable empirical gain is not the measured
barrel area. At 30 RPM, plate speed is 4 mm/s and estimated flow is 0.4 mL/s.
At a 20 mm/s nozzle speed that yields a 20 mm2 bead area (about 5.05 mm diameter).
A 3 mm outlet does not guarantee a 3 mm deposited bead: extrusion and arm speed
change area. The supplied round profile approximates the opening silhouette;
the generic star is not a measured nozzle.

No fluid spreading, surface interaction, pressure, startup lag, ooze, motor
acceleration, forces, stalls or skipped steps are modeled. Dots are centered at
the nozzle and can overlap a surface; no cake surface is inferred. Straight
segments are individually capped and may overlap at corners. Very slow movement
below the sampling distance is represented as dots. Retraction does not erase
material or model pressure recovery. Missing TF intervals are intentionally not
rendered retrospectively. Flow total may therefore exceed displayed volume.

History stops creating new markers at 1000 by default. Clear the preview to
resume. Increase only if RViz performance allows; full snapshots grow with
history. Previously deposited material stays fixed in the reference frame.

## Installation on the VM

The ZIP contains source paths relative to the existing cake-robot repository.
It is an update, not a standalone replacement repository. Keep your existing CAD
meshes and external course Kinova installation. No cake_moveit files are changed.

Before applying, stop the old preview and motor nodes. In the **host VM**:

```bash
cd ~/workspaces/cake-robot
tar -czf ~/workspaces/dispenser-before-frosting-$(date +%Y%m%d-%H%M%S).tar.gz \
  ros2_ws/src/cake_dispenser_description ros2_ws/src/cake_dispenser_control
unzip ~/workspaces/cake-frosting-update.zip -d .
```

If unzip asks to replace an existing file, use `A` only after making the backup.
The archive does not include or replace mesh files. Do not run these commands
from inside the container; the host owns the repository and handles transfers.

Inside the existing course container (open with `docker exec -it cake_robot bash`):

```bash
cd ~/workspaces/cake-robot/ros2_ws
colcon build --symlink-install --packages-select \
  cake_dispenser_description cake_dispenser_control
source install/setup.bash
ros2 launch cake_dispenser_control frosting.launch.py
```

Do not also launch the old motor/preview separately: use exactly one motor and
one joint-state publisher. The launch starts the model, sliders, motor, flow,
frosting and RViz. The shell is partly transparent. Hide its visual to see the
plate. RViz should load RobotModel and Frosting; if necessary add a MarkerArray
display subscribed to /dispenser/frosting with Reliable/Transient Local QoS.

## First check using the actual nozzle frame

In another container shell, source the workspace and command:

```bash
source ~/workspaces/cake-robot/ros2_ws/install/setup.bash
ros2 topic pub --rate 10 /dispenser/motor_rpm std_msgs/msg/Float64 '{data: 10.0}'
```

Expect plate travel at about 1.333 mm/s and flow near 0.133 mL/s. With the arm
stationary a dot grows at the nozzle; gently move an arm slider to lay material
along its path. Keep the plate slider untouched. Stop the publisher with Ctrl+C:
the motor should stop after its 0.5 s timeout. Further arm movement should not
lay material. Manual slider motion is a visualization test, not a planned path.

Inspect rate and cumulative volume (multiply either by 1e6 to obtain mL/s or mL):

```bash
ros2 topic echo /dispenser/flow_rate --once
ros2 topic echo /dispenser/volume --once
ros2 service call /dispenser/stop std_srvs/srv/Trigger '{}'
ros2 service call /dispenser/clear_frosting std_srvs/srv/Trigger '{}'
```

Clear removes markers only. It does not reset plate position or flow volume.
Restarting the motor resets its ideal plate position to the configured initial
position; this is a simulation reset, not physical homing. Retract by publishing
negative RPM at 10 Hz. At the compression limit, positive RPM must produce no
further flow. For a clean run, stop the publisher and restart the combined launch.

## Optional repeatable visual demo

Stop the combined launch, then run:

```bash
ros2 launch cake_dispenser_control frosting.launch.py \
  demo:=true nozzle_frame:=demo_nozzle_tip
```

The synthetic nozzle moves around a 50 mm radius circle at 20 mm/s, independent
of the arm. Start the 10 RPM publisher in another terminal. A single revolution
lasts about 15.7 s. Stop before multiple loops overlap when comparing thickness.
Changing RPM should change the bead area; restarting with `profile:=star` tests
ridged geometry. Keep the measured round nozzle profile as `round` in real use.
Do not confuse this synthetic TF demo with the team's real nozzle path.

## Changing calibration and geometry

Edit config/dispenser.yaml, rebuild the package, then restart the launch. ROS
parameters are read at startup, not dynamically. If changing motor speed or stroke,
keep the flow estimator's speed/stroke limits consistent with the motor and URDF.
The 10 percent speed tolerance filters discontinuities, not hardware faults.

Fit effective_area_m2 from a known positive plate displacement dx:

  effective_area_m2 = dispensed volume in m3 / dx in m

To use a scale: volume = dispensed mass / measured frosting density, using
consistent units. Repeat at several speeds and fill levels; validate on trials
not used for the fit. Record nozzle, temperature, frosting recipe and uncertainty.
Do not treat a bag as a rigid piston or infer density from mass alone.

Display launch still accepts dispenser_xyz, dispenser_rpy, nozzle_xyz. To override
mount settings while running the combined launch, use preview:=false and start
display.launch.py separately with the desired arguments. For an external Gazebo
clock use use_sim_time:=true on every participating launch; no /clock means no
simulated-time motion. The default is wall time for this standalone RViz preview.

## Checks completed here

10 standard-library unit tests passed, including subcases for round/star closed
mesh volume, watertight edge topology, quaternion axes, thickness scaling, dot
volume, flow units, retraction, invalid input, resets and discontinuities. Python
syntax and package/Xacro XML were parsed. Original CAD meshes, motor.py and all
cake_moveit source files were preserved byte-for-byte.

ROS, Xacro expansion, colcon build, RViz rendering and end-to-end topic behavior
need verification in the course container. This development environment does not
have ROS installed. Unit tests do not establish runtime integration.

Run numerical tests inside the VM container:

```bash
cd ~/workspaces/cake-robot/ros2_ws
PYTHONPATH=src/cake_dispenser_control python3 -m unittest discover \
  -s src/cake_dispenser_control/test -p test_deposition_model.py -v
```

## Remaining integration work

1. Update cake_coordinates/arm targeting to use the complete perpendicular nozzle
   transform (position AND orientation), not the old axial tool-length offset.
2. Load the same combined robot model in MoveIt and Gazebo; add simplified
   dispenser collision geometry. The current preview is not collision-aware.
3. Start/stop/rate dispensing from draw_design with an independent command
   heartbeat, explicit failure/stop handling and a measured nozzle-speed policy.
   Blocking MoveIt execution must not starve the motor watchdog.
4. Reproduce coordinated arm paths and validate deposited dimensions and flow.
5. Arduino serial integration is separate; this launch contains no hardware driver.

## Source references

ROS Marker message definition and TF listener API are the basis for the RViz/TF
interfaces; the pure geometric and empirical flow model is project code:
- https://github.com/ros2/common_interfaces/blob/jazzy/visualization_msgs/msg/Marker.msg
- https://github.com/ros2/geometry2/tree/jazzy/tf2_ros_py
