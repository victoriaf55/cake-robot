# Require an active command before counting extrusion

This patch keeps the existing trajectory interface: positive RPM messages on
/dispenser/motor_rpm enable forward dispensing, zero stops it, and negative RPM
retracts without depositing material. A continuous heartbeat is still required.
No trajectory, arm-motion, CAD, launch or motor-driver source is changed.

## Reason for the change

The flow estimator and synchronized renderer previously integrated every positive
measured plate displacement. Gazebo can disturb the prismatic joint slightly
while the arm accelerates, even when the target position is held. Thus a small
positive disturbance could be interpreted as frosting during a non-dispensing
approach. A zero flow sample taken after the move cannot prove the magnitude or
cause of a transient during the approach; this patch enforces the intended
command contract regardless of those small disturbances.

Both consumers now require a fresh positive RPM command for the entire measured
interval. They keep tracking the plate baseline while disabled, so starting
extrusion does not count previous uncommanded movement. Zero, reverse, nonfinite
commands, stale commands, and clock changes disable permission. Repeated forward
heartbeats preserve the enable start time rather than dropping an interval at
every heartbeat. Measured positive plate motion still determines how much volume
is produced; a command by itself produces no frosting if the plate does not move.
The timestamp alignment added in bead-timing-fix is preserved.

This is an ideal command-gated simulation: it intentionally does not model ooze
or residual pressure after a stop. The motor's physical dynamics model is not
changed and the command gate is not a substitute for an Arduino hardware stop.

## Settings

The renderer reads command_timeout_s from the running dispenser_motor node.
The flow node has a new optional command_timeout_s parameter defaulting to 0.5 s,
matching the current motor setting. If changing the motor timeout later, keep the
flow node's command_timeout_s consistent and restart the participating nodes.
No new dependency is introduced beyond the previous rcl_interfaces dependency.

## Install

Stop the combined simulation and test scripts with Ctrl+C first. In a HOST VM
terminal outside the container:

```bash
cd ~/workspaces/cake-robot
tar -czf ~/workspaces/dispenser-before-command-fix-$(date +%Y%m%d-%H%M%S).tar.gz \
  ros2_ws/src/cake_dispenser_control
sudo chown -R "$(id -un):$(id -gn)" ros2_ws/src/cake_dispenser_control
unzip -o ~/workspaces/dispensing-command-fix.zip -d .
```

Inside the course container:

```bash
cd ~/workspaces/cake-robot/ros2_ws
colcon build --symlink-install --packages-select cake_dispenser_control
source install/setup.bash
ros2 launch cake_dispenser_control simulation.launch.py
```

Look for 'Command-gated, timestamp-synchronized frosting ready'. Do not also
start the old preview, separate motor/flow/frosting nodes, or manual RPM publishers.

## Verify on the VM

In the second container shell, source the workspace and clear frosting before
moving. Clearing before the approach is important: we want to see any new trail.

```bash
source ~/workspaces/cake-robot/ros2_ws/install/setup.bash
ros2 service call /dispenser/clear_frosting std_srvs/srv/Trigger '{}'
python3 ~/workspaces/cake-robot/ros2_ws/src/cake_dispenser_control/cake_dispenser_control/test_drawing_pose.py \
  --ros-args -p use_sim_time:=true -p execute:=true
```

Expect no frosting during the approach, including when no RPM message has ever
been sent after startup. Then run the existing speed-controlled circle:

```bash
python3 ~/workspaces/cake-robot/ros2_ws/src/cake_dispenser_control/cake_dispenser_control/test_speed_frosting_circle.py \
  --ros-args -p use_sim_time:=true -p execute:=true -p dispense:=true
```

Expect material during the circle and automatic stop afterward. A dry movement
or reverse motor command should add no new material. Ensure enough stroke remains.

## Checks performed

26 numerical unit tests passed, including 8 new command-gate tests. They cover
uncommanded positive plate disturbance, no retrospective extrusion on enable,
continuous forward heartbeats, zero/reverse, command loss and resumption, clock
reset, invalid RPM, and disabled baseline tracking. Existing timestamp-history
and bead-geometry regression tests passed. All included Python source parsed.
ROS startup and visible behavior still require testing in the course container.

Run tests:

```bash
cd ~/workspaces/cake-robot/ros2_ws
PYTHONPATH=src/cake_dispenser_control python3 -m unittest discover \
  -s src/cake_dispenser_control/test -p 'test_*model.py' -v
PYTHONPATH=src/cake_dispenser_control python3 -m unittest discover \
  -s src/cake_dispenser_control/test -p 'test_stamped_volume.py' -v
PYTHONPATH=src/cake_dispenser_control python3 -m unittest discover \
  -s src/cake_dispenser_control/test -p 'test_dispense_gate.py' -v
```

For rollback, stop the simulation, restore the control package from the backup,
rebuild and restart. Keep the timestamp synchronization patch when comparing
only the effect of the command gate.
