# Reviewed team integration update

Based on cake-robot-main (2).zip. This supersedes the earlier integration
experiments; it keeps this upload's tool-transform and complete-stroke approach.

## Changes

- Preserve the team's conversion from desired nozzle pose to end_effector_link.
- Add icing_backend:=dispenser for the existing motor/flow/frosting simulator.
  The optional import avoids a circular required dependency with cake_moveit.
- Both team drawing and standalone demo use one dispenser_client.py. The client
  reads running model settings and updates RPM from measured nozzle speed.
- Keep only the newest plate feedback sample; allow 50 ms of simulation clock
  arrival skew while retaining a 0.5 s stale-feedback timeout. Feedback errors
  identify the timing/position condition instead of combining them.
- Check estimated remaining plate stroke before each simulated design.
- Never turn icing on for a rejected goal. For serial icing, also require fresh
  observed arm movement after submission before ON. This can leave a short
  initial gap; it is not hardware-synchronized triggering and needs calibration.
- Retain submitted-but-unresolved goals for cancellation. Confirm terminal action
  state, not just cancel acknowledgment, before any cleanup return movement.
- Stop icing before cancellation; do not return after an unconfirmed stop, motor
  fault, or interrupted/failed approach whose execution state is uncertain.
- Stop waiting on an executing stroke if its motor backend reports a fault, then
  cancel through the normal cleanup path. Stop failures prevent return motion.
- Attach the CAD fixed-dispenser bounding envelope to the course hardware model,
  with gripper touch links, after gripping. The combined simulation already
  contains its dispenser collision model, so no duplicate attachment is added.
- Correct the single-link/two-visual scene test.

Existing firmware, serial protocol, recognition algorithm, design generation,
mount values and hardware YAML parameters are preserved. The physical profile
still needs measured camera/tool geometry and real flow calibration. The attached
box is a conservative CAD bound, not a measured mount or payload model. It stays
attached in MoveIt's scene while the physical gripper holds the tool; remove or
update that object deliberately if the physical dispenser is removed or moved.

## Install and build

Stop running launch/drawing processes before rebuilding. Back up or commit your
current work. The full ZIP contains a cake-robot/ directory; extract into the VM's
~/workspaces directory. Review conflicting teammate edits before overwriting.
Do not apply any earlier integration ZIP on top of this update.

Inside the course ROS container:

```bash
cd ~/workspaces/cake-robot/ros2_ws
colcon build --symlink-install --packages-up-to cake_dispenser_control
source install/setup.bash
ros2 launch cake_dispenser_control simulation.launch.py
```

Use exactly one Gazebo/MoveIt/control-manager startup. No physical serial device
is opened by the dispenser simulation backend.

## First combined test: small circle

In another sourced container shell:

```bash
source ~/workspaces/cake-robot/ros2_ws/install/setup.bash
ros2 control list_controllers
ros2 launch cake_dispenser_control team_drawing.launch.py
```

This EXECUTES a 4 cm configured circle through cake_moveit's draw_design program,
with simulated dispensing, on the existing configured cake. It does not resize
the cake. Use a fresh simulation so remaining plate stroke is available. Watch
frosting in RViz and the arm/plate in Gazebo. Keep draw_demo stopped.
Expected: OFF during approach/descent, material during drawing, OFF before lift.
There is no planning-only switch in the team's draw_design entry point.

For star or smiley, use design:=star or design:=smiley after the circle passes.

## Synthetic CV test

Start the simulation with the existing synthetic camera and detector:

```bash
ros2 launch cake_dispenser_control simulation.launch.py cv:=true
```

In another sourced shell:

```bash
ros2 launch cake_dispenser_control team_drawing.launch.py source:=cv
```

CV uses the detected cake's full usable area, overriding the small configured
fitting disk, so this is a larger test. The synthetic source is deterministic
and does not model real depth noise, occlusion or lighting.
manage_scene:=false in the team simulation preset uses the combined scene. If
using a different detected cake location/shape, update that scene to match.

## Physical path

Use docs/PHYSICAL_KINOVA_RUN.md and its hardware/dry-run profiles. The simulation
client is not selected by those profiles. The physical profile still uses serial
RATE/ON/OFF and measured end-effector transform conversion. The new collision box
may reject a formerly accepted pose that intersected the dispenser envelope;
inspect that collision and the calibration rather than disabling checks.

## Validation and remaining work

70 non-ROS tests pass, including real-method tests with mocked action/TF/services:
rejected and delayed goals, terminal cancellation, failed OFF, uncertain approach,
physical motion-start gating, attached-envelope placement, RPM conversion,
feedback skew/staleness, travel capacity, and the original transform/serial tests.
Python, XML and YAML syntax were checked. No ROS/Gazebo runtime is available in
this editing environment; colcon installation and the combined drawing run must
be verified on the course VM. No physical hardware validation is claimed.

Arm-action acceptance/movement observation cannot provide exact extrusion timing.
Fixed physical plunger rate is not proportional nozzle-speed control. Real flow,
start/stop delay, bag pressure and residual ooze require hardware calibration.
The existing cake collision approximation remains cylindrical; it does not model
all outer corners of a rectangular cake. The confirmed-terminal action state also
does not replace a physical emergency stop.
