# Dispenser simulation handoff

This package models ideal motor-to-plate motion, estimates extrusion from measured
positive plate displacement, and displays volume-scaled 3D frosting at the actual
nozzle frame. Its integrated drawing runner uses the team's design and CV output
with the mounted dispenser model. See the [root README](../../../README.md) for
container startup and the two-terminal demonstration.

## Commands

```bash
# All simulation components; no automatic arm movement or extrusion.
ros2 launch cake_dispenser_control simulation.launch.py

# In a second sourced shell: plan then draw one design.
ros2 launch cake_dispenser_control demo.launch.py
ros2 launch cake_dispenser_control demo.launch.py execute:=true dispense:=true

# Keep prompting for designs and edge inset; n exits.
ros2 launch cake_dispenser_control demo.launch.py \
  interactive:=true execute:=true dispense:=true

# Or start simulation.launch.py with cv:=true, then use detected geometry.
ros2 launch cake_dispenser_control demo.launch.py geometry_source:=cv \
  interactive:=true execute:=true dispense:=true
```

Registered executables: `motor`, `flow`, `frosting`, `scene`, `gazebo_scene`,
`prepare_demo`, `draw_demo`, `synthetic_camera`, and the older synthetic
`demo_nozzle` test. The
`demo_nozzle` test is not arm motion. Use only one drawing/RPM command publisher.
The direct `draw_demo` and `prepare_demo` executables default to planning only and
need `--ros-args -p use_sim_time:=true` when used with Gazebo.

`demo.launch.py` accepts `action:=prepare|draw`, `design:=circle|star|smiley`,
`interactive:=true|false`, `geometry_source:=configured|cv`,
`execute:=true|false` and `dispense:=true|false`. It loads `config/demo.yaml`.
The executed draw action closes the simulated gripper from its open starting
position to the saved dispenser-holding position, then prepares the actual nozzle.
With CV selected, it captures one fresh valid `/cake_detection/result`. Before
each interactive design, enter an edge inset in millimetres or press Enter to
retain the preceding value. The same captured cake center and boundary are reused;
only the usable drawing radius changes. The synthetic camera is a
noise-free source that exercises the real segmentation, depth, and TF code; it
does not model RealSense noise, shadows, occlusion, or Gazebo rendering.

The physical `cake_moveit draw_design` workflow remains separate. Its hardware
YAML sets `confirm_gripper_ready: true`, so after reaching the camera-clear retract
pose it tells the user to insert the dispenser and waits for `ready` before closing.

## Saved working configuration

| File | Parameters |
| --- | --- |
| `config/dispenser.yaml` | 8 mm/rev assumed screw lead, 1:1 ratio, 57 mm stroke, 37.5 RPM cap, uncalibrated 0.0001 m2 effective-area gain; 3000 frosting markers |
| `config/scene.yaml` | Shared wildcard ROS parameters for both scene nodes: cake center (0.60,0), diameter 0.3048 m, height 0.020 m, platform top -0.0001 m, size (1.60,1.0,0.05) m, Gazebo base height 0.30 m |
| `config/demo.yaml` | 0.1424 m default drawing radius, cake top 0.0199 m, 10 mm default inset, nozzle gap 0.002 m, 2.5 mm bead, simulated gripper closes to 0.529958 rad |
| Description package Xacro | Parent `end_effector_link`, mount XYZ (0.080,0,0.130) m and RPY (0,-pi/2,0), nozzle CAD position (0.00525,0,0) m |
| Description package RViz config | Robot, cake/platform and frosting displays, camera tool and overview viewpoint |

If changing scene placement, update `demo.yaml` path settings as well; direct
executable defaults are the saved baseline. Rebuild and restart the whole scene.
Changing a ROS parameter during a run does not update every consumer; nodes read
most settings at startup. Keep motor/flow stroke, speed and watchdog settings
consistent. `scene.yaml` is passed only to the scene nodes; its wildcard keys do
not alter unrelated nodes.

## Input and output contract

| Interface | Type | Meaning |
| --- | --- | --- |
| `/dispenser/motor_rpm` | `std_msgs/msg/Float64` | Positive compresses, zero holds, negative retracts. Send repeatedly; motor timeout defaults to 0.5 s. Demo uses 20 Hz. |
| `/dispenser/stop` | `std_srvs/srv/Trigger` | Stop ideal motor integration and retain current target position; does not cancel an arm trajectory. A continuing RPM publisher can command motion again. |
| `/dispenser_plate_controller/commands` | `std_msgs/msg/Float64MultiArray` | One desired plate position in meters, sent by motor's optional Gazebo output. Do not independently command it while motor output is active. |
| `/joint_states` | `sensor_msgs/msg/JointState` | Actual simulated arm/gripper/plate feedback from Gazebo. Use joint names, not array ordering. |
| `/dispenser/joint_states` | `sensor_msgs/msg/JointState` | Motor model's computed plate target, used in standalone previews. This is not Gazebo feedback. |
| `/dispenser/flow_rate` | `std_msgs/msg/Float64` | Estimated instantaneous m3/s from measured forward plate movement, gated by a fresh positive command. Multiply by 1e6 for mL/s. |
| `/dispenser/volume` | `std_msgs/msg/Float64` | Estimated cumulative m3 in the current flow-node session. |
| `/dispenser/frosting` | `visualization_msgs/msg/MarkerArray` | Persistent RViz bead/dot geometry; includes periodic full snapshots. |
| `/dispenser/clear_frosting` | `std_srvs/srv/Trigger` | Clear visual history only. Does not reset plate, flow total or the Gazebo world. |
| `/cake_scene/markers` | `visualization_msgs/msg/MarkerArray` | RViz cake/platform geometry; matching MoveIt objects are applied separately. |

The renderer reads measured plate displacement and samples its cumulative volume
at the nozzle TF timestamp. Duplicate TF samples are skipped. No new material is
counted without a fresh forward command; zero/reverse/uncommanded motion does not
deposit material. This intentionally excludes residual ooze physics.

The optional demo computes Q = bead_area * measured_nozzle_speed, then
RPM = Q * 60 * motor_to_screw_ratio / (effective_area_m2 * screw_lead_m_per_rev).
The bead uses measured plate movement, so commanded speed alone cannot create
material if the simulated plate is stationary or at a limit. RPM saturation and
feedback delay can prevent a perfectly uniform bead. Bead cross sections are
round or a generic star profile, not a fluid model of nozzle spreading.

## Frames and scenes

MoveIt's arm chain ends at `dispenser_nozzle_tip`; plan a complete nozzle pose
(position and orientation). The old scalar axial `nozzle_offset` calculation in
the team's CLI is not applicable to this perpendicular mount.

In ROS TF, base_link is at zero relative to the model's world link. The course
Gazebo spawn puts that arm model 0.30 m above Gazebo ground. The Gazebo scene uses
the same `gazebo_base_height_m`, so its cake top is 0.3199 m in Gazebo ground
coordinates and 0.0199 m in base_link. This offset is a simulator spawn convention,
not an extra nozzle transform. The mirror currently supports base_link-aligned
scenes only. Changing base orientation requires a full scene transform.

`scene_geometry.py` supplies the box/cylinder definitions to both scene nodes.
`scene` publishes markers and applies collision objects to MoveIt.
`gazebo_scene` generates one static visual-only SDF model named `cake_demo_scene`
and creates it via `/world/empty/create`, then exits cleanly. Visual-only geometry
preserves the already-tested dynamics; it does not introduce contact forces.
Frosting remains RViz-only. To omit the Gazebo mirror:

```bash
ros2 launch cake_dispenser_control simulation.launch.py gazebo_scene:=false
```

Restart the Gazebo world to apply geometry changes; the spawner does not silently
rename existing models or replace objects during motion.

## Validation and limitations

User-verified on the course VM before this handoff update:

- Plate movement from RPM, stroke clamp and command timeout.
- Gazebo plate feedback and all four active controllers.
- No frosting on approach; extrusion during drawing; stop after drawing.
- Small circle, star and smiley, including separate-stroke transfers.
- Full-size circle at X=0.60 m with 2.5 mm bead, including the complete visible
  circle after increasing history from 1000 to 3000 markers.

The newly registered demo aliases, saved preset launch and Gazebo visual mirror
still need one startup/demonstration check on the VM. Their core source routines
were verified previously, but numerical and syntax checks do not replace ROS
runtime verification. No real motor, Arduino, physical grip, fluid rheology or
force validation is established. The 12-inch cake is a configured assumption.
The 8 mm lead, flow gain and Gazebo inertias remain provisional.

Full-size star and smiley are not yet user-verified. Long designs can exceed the
remaining virtual stroke; the demo checks estimated demand before execution.
Do not enlarge joint limits or alter the calibration gain merely to bypass that
check. A fresh simulation restores a full virtual stroke; this is not hardware
homing.

## Troubleshooting and shutdown

- If a package cannot be imported, source `install/setup.bash` in that shell. On
  a fresh checkout build `--packages-up-to cake_dispenser_control`, which includes
  `cake_moveit` and its local camera dependency.
- If controllers are already loaded or node names are duplicated, stop old
  launches and their Gazebo processes before restarting. Inspect `ros2 node list`
  and `pgrep -af 'ros2 launch cake_dispenser_control|gz sim'`; target only confirmed
  stale processes rather than indiscriminately killing ROS.
- If MoveIt or RViz exits, inspect that process's log. Their occasional exits on
  the VM were not diagnosed; the handoff does not claim to fix them. Restart the
  combined launch so the MoveIt collision scene is reapplied. Do not launch a
  second MoveIt while one is running.
- For RViz alone, use `rviz2 -d "$(ros2 pkg prefix --share cake_dispenser_description)/config/frosting.rviz" --ros-args -p use_sim_time:=true`.
- For missing Gazebo visuals, check `gz service --list` for `/world/empty/create`.
  The spawner retries startup and reports whether creation was confirmed. This
  does not affect the existing MoveIt collision objects. See
  https://gazebosim.org/api/sim/8/entity_creation.html for the service contract.
- `Frosting history full` means visualization capacity was reached, not necessarily
  that motor movement stopped. Clear the visual history before the next run.
- The older `prepare_demo` helper can emit `Destroyable` cleanup exceptions after
  reporting a successful plan. This separate shutdown issue remains unresolved.

Stop a drawing with Ctrl+C, allow its cleanup to send zero/stop, then stop the
simulation with Ctrl+C. Closing FastX terminals alone previously left processes
running. Before closing the original container shell, stop child launches.

## Numerical checks

Inside the sourced workspace:

```bash
cd ~/workspaces/cake-robot/ros2_ws
for pattern in test_deposition_model.py test_dispense_gate.py test_stamped_volume.py test_scene_geometry.py test_synthetic_camera_model.py; do
  PYTHONPATH=src/cake_dispenser_control python3 -m unittest discover \
    -s src/cake_dispenser_control/test -p "$pattern" -v || break
done
```

These check volume accounting, command permissions, synchronized sampling and
scene alignment. Package-template style/license tests are separate.

## Main team drawing entry point

After starting simulation.launch.py, run team_drawing.launch.py for a configured
4 cm circle. The team's draw_design calls dispenser_client.py, also used by the
standalone demo. Do not run both drawing programs simultaneously. See
../../../../docs/TEAM_INTEGRATION_UPDATE.md in the source repository for details.
