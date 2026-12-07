# Cake design simulation

`draw_design` has three choices: **1 / circle**, **2 / star**, and
**3 / smiley**. Run it without a design key for an interactive session, or give
one key for a single design. The arm configuration remains the midterm's six-joint
Kinova Gen3 Lite (`arm`, `base_link`, `end_effector_link`). Start your course's
external robot simulator, controllers, MoveIt, and RViz first; those launch
packages are not included in this repository.

Build in your ROS environment:

```bash
cd ros2_ws
colcon build --packages-select project_cameras cake_moveit
source install/setup.bash
```

For a camera-free run, explicitly select configured geometry. This example models
a 10 cm nozzle extending along tool-local +Z; replace that length with your
simulated tool's length. `use_sim_time` must match your simulator.

```bash
ros2 run cake_moveit pen --ros-args -p use_sim_time:=true -p nozzle_offset:=0.10 -p width:=0.004
# Separate terminal, with the same workspace sourced:
ros2 run cake_moveit draw_design --source configured --ros-args -p use_sim_time:=true -p nozzle_offset:=0.10 -p visualize_pen:=true
```

Add a Marker display for `/pen_trail` in RViz, fixed frame `base_link`. The trail
records measured TF motion at the nozzle tip while icing is enabled. If your URDF
already provides a nozzle-tip frame, set the pen's `tip` to it and leave the pen's
`nozzle_offset` at zero. The motion node still needs the end-effector-to-tip length.
After reaching the safe hover above the cake center, the interactive command prompts:

```text
Design: [1] circle  [2] star  [3] smiley  [n] exit:
```

Each choice draws onto the same cake geometry and returns to that shared safe
hover. Enter `n`, `q`, `quit`, or `exit` to turn icing off and finish.
The RViz trail is cleared once at session startup, so sequential designs remain
visible together. To retain the former one-design behavior, supply a key:
`ros2 run cake_moveit draw_design 3 --source configured ...`.

For CV placement, run the existing RealSense driver and calibrated camera mount
TF from `project_cameras`, then:

```bash
ros2 run cake_moveit detect_cake
ros2 run cake_moveit draw_design --source cv --ros-args -p nozzle_offset:=0.10 -p visualize_pen:=true
```

Match `use_sim_time` across all nodes when using a simulated camera. CV is the
default source; it never silently falls back to the configured cake. The drawing
node waits up to 10 seconds for a new valid `/cake_detection/result` message and
freezes that geometry for the whole interactive session. The cake must stay stationary. The detector
processes each received image once rather than repeatedly publishing a frozen
image. The updated detector matches color/depth timestamps and rejects stale
frames before publishing metric geometry.

The current CV JSON contract is:

- `shape`: `circle` or `rectangle`; `geometry_valid`: `true`.
- `frame_id`: `base_link`; `units`: `m`.
- `center_base_m`: `[x, y, cake_top_z]`.
- Circle: `radius_m`; rectangle: four `corners_base_m` points.

The drawing code uses radius minus inset for circles. For rectangles it builds
the corner hull and uses the minimum distance from center to an edge minus inset.
Saved legacy detections with `boundary_base_m` and `boundary_sample_count` are
also supported. Invalid geometry is rejected; available boundary/corner heights
must vary by no more than 10 mm. Radius-only circle messages have no rim heights,
so their horizontal surface cannot be checked by the drawing code.

The new detector projects boundary pixels using center depth, assuming a plane
at constant optical depth. Camera alignment and a horizontal cake remain geometry
assumptions, not independently measured surface orientation. No tilt is followed.
Circle and star are one stroke; smiley has outline, two eyes, and mouth strokes.

For configured geometry, center, cake height, diameter, inset, gap, clearance,
segment count, and tabletop height retain the root README defaults. Override them
as ROS parameters, e.g. `-p center_x:=0.35 -p diameter:=0.25`. CV replaces center,
size, and cake-top height; tabletop height remains a configured scene parameter.
The nozzle offset must be positive and explicitly supplied in both modes.

## Preview and checks without ROS

From the repository root:

```bash
PYTHONPATH=ros2_ws/src/cake_moveit python3 -m cake_moveit.scripts.designs 3
# Optional: saved metric CV JSON instead of the configured cake
PYTHONPATH=ros2_ws/src/cake_moveit python3 -m cake_moveit.scripts.designs 2 --detection cake.json
python3 -m unittest discover -s tests -v
```

The preview prints the fitted area and nozzle-tip strokes in meters. After a ROS
build, the equivalent executable is `ros2 run cake_moveit preview_design 3`.

## Motion and icing integration

`designs.py` separates geometry from ROS and executes the same stroke/lift pattern
as the midterm, now in XY with a downward tool. The initial approach is planned in
free space; descents, drawing, lifts, and transfers require complete Cartesian
segments. Motion failures are not retried and do not trigger recovery motions.
Icing OFF is attempted in a `finally` block around each stroke. Stop failures
prevent lifts and further strokes. Ctrl+C runs cleanup while ROS is still active;
this is not an emergency stop for an already executing robot trajectory.

`DrawDesign.set_icing()` uses `icing_backend:=simulation` by default. It updates
`/icing/simulated_enabled` (`std_msgs/Bool`) and the optional RViz pen. With
`icing_backend:=serial`, it also sends acknowledged commands to the stepper
firmware described below. The Bool topic remains visualization state, not a
hardware command topic or measured motor feedback.

This version uses the existing MoveIt helper to plan and execute each segment.
It can pause between segments while simulated icing remains on; continuous
Cartesian trajectory planning/time parameterization and flow-rate tuning are
needed before real icing. The scene includes the configured MoveIt table only;
no cake/nozzle collision model or Gazebo cake is spawned. Tool reachability,
scene synchronization, collision geometry, and actual execution still need
validation in the course ROS simulation. Automated local tests cover fitting,
design bounds, lift/transfer sequencing, and failures, not robot IK or controllers.


## Connecting the stepper motor

The original `cake_moveit/scripts/StepperMotorCode` is preserved. It automatically
dispenses 52 mm at boot, waits, and retracts; it cannot respond to drawing strokes.
Upload **`firmware/icing_stepper/icing_stepper.ino`** to your Arduino instead, using
the Arduino IDE with your actual board selected. This is a source-tree file; it
is not installed by colcon. Close the IDE Serial Monitor before running ROS.

The new firmware retains STEP pin 2, DIR pin 5, DOWN=LOW, 800 steps/mm, a
configurable 0.05--5.0 mm/s plunger speed, and a 52 mm cumulative forward travel
budget. Confirm these match the driver microstepping and mechanics. There is no automatic boot motion,
retraction, or homing. OFF stops stepping and holds position; it does not reverse
or depressurize the syringe. Before each board reset/power cycle, establish the
physical starting position: the travel counter is RAM-only and resets to zero.
Opening a serial port can reset some boards, so do not assume a previous run's
travel count survives reconnecting. Never run the original automatic sketch as
the serial-control firmware.

Install dependencies with your workspace's usual rosdep workflow (the package now
declares `python3-serial`), rebuild, and source the workspace. Enable hardware
explicitly and substitute your board's actual serial device:

```bash
ros2 run cake_moveit draw_design 2 --source cv --ros-args -p nozzle_offset:=0.10 -p icing_backend:=serial -p serial_port:=/dev/ttyACM0
```

`nozzle_offset:=0.10` remains an example, not a measured tool length. Omit the
serial parameters for simulation. Do not select serial mode during a simulated
arm run unless you intend to operate the physical dispenser.

At 115200 baud, newline-terminated commands are `HELLO`, `RATE <mm/s>`, `ON`,
`OFF`, and `PING`.
Success replies are `ACK <command>`. HELLO stops stepping but does not reset the
travel count or clear faults. ON starts/resumes forward dispensing; OFF stops
without retracting. A background Python thread sends PING every 200 ms, including
while MoveIt blocks on execution. Firmware stops and latches a fault after 750 ms
without ON/PING while dispensing, at the travel limit, or on an invalid command.
Faults reply `ERR WATCHDOG`, `ERR LIMIT`, or `ERR COMMAND`; OFF remains accepted.
Resetting the board clears faults, subject to the physical-start requirement above.

The Python adapter uses bounded reads and writes and requires an exact ACK;
communication failures latch locally and prevent another ON. It attempts OFF on
failure and shutdown. The drawing node checks motor faults before and after each
arm segment; it does not cancel an already executing segment. A firmware ACK
confirms command processing, not actual plunger movement or icing flow—there is
no encoder or flow sensor. The 52 mm budget allows `52 / rate` seconds of
cumulative ON time and can still be shorter than an entire design.

Serial read/write behavior follows the
[pySerial API](https://pyserial.readthedocs.io/en/latest/pyserial_api.html).
Local tests exercise ACKs, timeouts, fault latching, cleanup, and firmware boot,
ON/OFF, watchdog, and travel-limit behavior using mocked Arduino I/O. They do not
replace compilation for the actual board or ROS/USB/motor testing. In particular,
the physical flow rate and transform calibration still require hardware checks.

For the physical Kinova, calibrated D435i, full dispenser transform, elevated dry
run, and final serial-icing commands, follow
[`docs/PHYSICAL_KINOVA_RUN.md`](../../../docs/PHYSICAL_KINOVA_RUN.md).

## Reviewed integration behavior

See docs/TEAM_INTEGRATION_UPDATE.md for the current small-circle simulation test.
`icing_backend:=simulation` remains a no-motor visualization mode for physical dry
runs. `icing_backend:=dispenser` calls cake_dispenser_control's shared client and
requires the combined simulation; it is selected by team_drawing.launch.py.
`icing_backend:=serial` keeps Arduino RATE/ON/OFF. The team runner plans complete
strokes; the older paragraph about per-waypoint planning no longer describes it.
Serial ON follows accepted execution and observed fresh arm motion. Cleanup now
requires successful icing OFF and terminal action confirmation before returning.
The hardware dispenser gets an attached CAD collision envelope; measured mounting
and flow calibration are still required.
