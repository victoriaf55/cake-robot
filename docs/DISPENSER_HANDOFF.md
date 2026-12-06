# Dispenser subsystem handoff

The dispenser simulation accepts motor-speed commands, moves the compression
plate, estimates dispensed volume and renders a 3D bead at the true nozzle frame.
Its primary deliverable is the dispenser subsystem and integration contract.
The separate demo runner proves the subsystem against team-generated paths.

## Responsibility boundary

| Owner or scope | Code | Status |
| --- | --- | --- |
| Dispenser subsystem | `cake_dispenser_description`, `motor.py`, `flow.py`, `frosting.py`, `dispense_gate.py`, `stamped_volume.py`, `deposition_model.py` | Implemented; provisional physical parameters |
| Shared simulation setup | Gazebo/MoveIt adapters and launches, planning collision envelope, cake scene | Working setup; new Gazebo scene visuals need VM confirmation |
| Optional dispenser demonstration | `draw_simulation.py`, `demo.launch.py`, earlier motion tests | Reuses team design waypoints; not a replacement for original team drawing code |
| Team design/trajectory/vision | Existing `cake_moveit/scripts/designs.py`, `draw_design.py`, `arm.py`, `detect_cake.py` | Preserved unchanged by the handoff update |
| Team hardware backend | `icing.py`, Arduino firmware | Preserved; no serial device opened by dispenser simulation |

The original team drawing CLI still assumes an axial scalar nozzle offset. The
simulation runner avoids that assumption by targeting `dispenser_nozzle_tip`
directly in the nozzle-ended planning chain. The team can adopt that target-frame
convention in its own runner or compute the full rigid transform explicitly.
A scalar Z offset cannot represent the current perpendicular mount.

## Mechanical frame contract

- Parent: `end_effector_link`.
- Shell joint: translation (0.080, 0, 0.130) m; RPY (0, -pi/2, 0) rad.
- Nozzle relative to shell: translation (0.00525, 0, 0) m; RPY (pi, 0, 0).
- Nozzle translation in end_effector_link is therefore (0.080, 0, 0.13525) m.
- Compression plate coordinate is meters from the retracted CAD pose. Positive
  displacement moves toward shell-local -Z; limits are 0 to 0.057 m.
- CAD meshes retain root assembly coordinates and are scaled by 0.001.
- The mounting/grip and nozzle orientation are provisional; measure them on the
  physical assembly. Set the model transform once, then plan nozzle poses through TF.

## How a trajectory teammate commands the simulator

1. Start the combined simulation, which owns arm/plate controllers and feedback.
2. Keep dispensing disabled during approach, lifts and travel between strokes.
3. During a drawing stroke, publish positive `std_msgs/msg/Float64` motor RPM on
   `/dispenser/motor_rpm` continuously (20 Hz used in the demo).
4. Send zero on completion or failure, stop the heartbeat, and optionally call
   `/dispenser/stop` (`std_srvs/srv/Trigger`) for an acknowledged motor stop.
5. Cancel an arm trajectory separately when appropriate. The dispenser stop
   service does not cancel arm movement.

Use one motor-command publisher. A still-running publisher can restart the motor
after a stop service. If commands disappear, the default 0.5 s watchdog stops
ideal motor integration. In simulation only, negative RPM retracts without
creating new frosting. It is not physical homing.

For a target bead area A and measured nozzle speed v, the demo estimates Q=A*v.
The uncalibrated conversion gain is `effective_area_m2`, meaning dispensed volume
per meter of forward plate displacement. Required motor speed is:

```text
RPM = Q * 60 * motor_to_screw_ratio
      / (effective_area_m2 * screw_lead_m_per_rev)
```

Read those parameters from the running nodes rather than copying the current
assumptions into production trajectory code. Update rate commands independently
of blocking motion calls so the motor watchdog continues to receive heartbeats.
Only measured forward plate travel contributes volume, and only while a fresh
forward command permits dispensing. The synchronized renderer uses plate and
nozzle samples from matching simulation timestamps.

The team's `/icing/simulated_enabled` Bool is currently visualization/request
state, not an RPM command. It is not automatically consumed by this subsystem.
A team-owned adapter can use it to enable a speed-to-RPM coordinator. The team's
SerialIcing API exposes ON/OFF; simulation RPM support does not imply that the
current Arduino firmware supports variable-speed commands.

## Working demonstration preset

| Item | Value |
| --- | --- |
| Cake assumption | 304.8 mm diameter, 20 mm tall |
| Cake center | (0.60, 0) m in base_link |
| Cake top | 0.0199 m |
| Drawing circle radius | 0.1424 m, leaving a 10 mm inset |
| Nozzle gap | 2 mm |
| Bead target | 2.5 mm diameter |
| Initial prepared hover | (0.4576, 0, 0.0699) m, nozzle pointing down |
| Platform | 1.60 by 1.0 by 0.05 m, centered under the arm |
| Expected plate use | About 43.9 mm of 57 mm stroke for one full circle |
| Frosting visual history | 3000 markers; clear before another design |

The original X=0.31 m low cake placement produced colliding or unsolved targets
near the base. The X=0.60 m circle was successfully planned and executed on the
VM. The preset records that result; it is not a guarantee that every design,
mount adjustment or future scene placement is reachable.

## Start and handoff commands

Inside a sourced course container:

```bash
ros2 launch cake_dispenser_control simulation.launch.py
```

In a second sourced shell, plan then execute preparation and drawing:

```bash
ros2 launch cake_dispenser_control demo.launch.py action:=prepare
ros2 launch cake_dispenser_control demo.launch.py action:=prepare execute:=true
ros2 launch cake_dispenser_control demo.launch.py
ros2 launch cake_dispenser_control demo.launch.py execute:=true dispense:=true
```

Aliases are also registered as `ros2 run cake_dispenser_control prepare_demo` and
`ros2 run cake_dispenser_control draw_demo`; with Gazebo add
`--ros-args -p use_sim_time:=true`. Both default to planning only.

The new Gazebo cake/table use the same primitive definitions and scene parameters
as RViz/MoveIt, offset upward by the arm's 0.30 m Gazebo spawn height. They are
visual-only to preserve tested dynamics. The 3D frosting remains in RViz.

## Established results and remaining work

Established by user runs: all four controllers active, planned arm motion,
commanded Gazebo plate motion, no extrusion during approach, automatic start/stop,
small circle/star/smiley, and a complete full-size circle on the configured cake.
Timestamp and command-permission corrections were verified in follow-up runs.

Remaining hardware work: confirm motor/driver settings and screw lead; calibrate
mass/volume per displacement; measure mounting and payload; integrate the team's
Arduino protocol and establish homing/limit behavior. Force, motor stall, bag
pressure, real flow accuracy and residual ooze are not validated by this model.

Remaining optional team integration: live cake detections, original CLI adoption
of the nozzle transform, and full-size star/smiley verification. The new handoff
aliases/preset and Gazebo visuals need a short course-VM startup check. Intermittent
MoveIt/RViz exits and older pose-helper shutdown warnings remain undiagnosed.

## Commit and share after VM verification

Run Git on the HOST VM, not inside the container. Inspect changes first:

```bash
cd ~/workspaces/cake-robot
git status --short
git diff --stat
```

Stage only the handoff files and dispenser packages, then inspect and commit:

```bash
git add README.md docs/DISPENSER_HANDOFF.md \
  ros2_ws/src/cake_dispenser_control \
  ros2_ws/src/cake_dispenser_description/config/frosting.rviz
git --no-pager diff --cached --stat
git commit -m "Package dispenser handoff and add Gazebo cake visuals"
git push -u origin end-effector-simulation
```

If GitHub still denies write access, retain the local commits and have the repo
owner grant Caramio-6 write access and accept that invitation before retrying.
No force push or merge to main is needed. Push status must be checked on the VM;
this source-only snapshot does not establish remote access or publish a branch.

## Checks on this handoff update

31 numerical checks passed: the existing 26 flow, command-gate and timestamp
checks plus 5 scene/preset checks. The new checks cover SDF/ROS coordinate
alignment, the 0.30 m spawn offset, configured cake support, invalid geometry,
planning-only demo defaults and stroke capacity for the configured circle.
Python, XML and YAML/RViz syntax were checked. All registered executable targets
and package data files exist. Team source, meshes and motor.py were compared
byte-for-byte with the uploaded snapshot and preserved.

The editing environment has no ROS runtime; colcon installation, Gazebo entity
creation, ROS parameter-file loading and visual alignment must still be checked
on the course VM before calling the new packaging/visual update verified. No
GitHub push was performed while preparing this update.
