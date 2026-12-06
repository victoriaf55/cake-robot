# Timestamp alignment for frosting geometry

The controller test recorded in bead-consistency.tar.gz was analyzed directly
from its MCAP data. No ROS installation was available for an end-to-end test.

## What the recording establishes

- It contains 82,207 joint-state messages, 1,649 dynamic TF messages, 80,102 flow
  messages and 218 motor-command messages over about 105.5 wall-clock seconds.
- During the interior of the dispensing interval, reconstructed nozzle speed
  varied. The 5th to 95th percentiles were approximately 4.17 to 8.35 mm/s.
- Motor commands vary with that speed; changes in RPM alone are not evidence of
  a fault, since this controller is supposed to follow nozzle motion.
- Integrating measured plate displacement at matching nozzle timestamps gives
  an estimated bead diameter near 3 mm: median 3.01 mm, 5th to 95th percentiles
  about 2.84 to 3.18 mm. These are geometric estimates using the current
  uncalibrated gain, not measurements of real frosting or RViz geometry.

The reconstruction uses the saved perpendicular mount and nozzle offset:
end_effector_link to nozzle translation is (0.080, 0, 0.13525) m. Dynamic TFs
are composed through the arm to obtain the nozzle position in base_link. Since
base_link is fixed, this has the same translational speed as world coordinates.
The first and last 0.8 wall-clock seconds of positive commands are excluded from
these interior statistics; intervals moving below 0.1 mm/s are excluded.

The bag did not record /dispenser/frosting or /dispenser/volume, so it cannot
establish exactly which displayed segments were thick, nor quantify visual
improvement from the patch. Some real control/plate-response variation remains.

## Identified renderer issue and targeted change

The old renderer pairs the most recently received cumulative volume with the
latest available TF pose. They need not represent the same time. Rendering and
TF both run around 20 Hz, while plate feedback arrives around 1 kHz. A repeated
TF sample can be treated as a stationary dot while fresh volume arrives, followed
by a segment with a mismatched volume/distance ratio.

The replacement renderer:

1. Buffers stamped measured plate positions from /joint_states.
2. Integrates positive displacement using the same uncalibrated gain used by the
   running flow node. It reads gain, stroke and speed-limit parameters at startup.
3. Interpolates cumulative volume at the common nozzle TF timestamp.
4. Processes each new TF timestamp once, pairing volume and distance from the
   same interval. It does not extrapolate missing plate data or force a constant
   bead width.
5. Preserves actual stationary extrusion dots, flow-dependent profile sizing,
   clear service and bounded history.

The motor, speed controller, trajectories, CAD, launch files and team movement
code are not modified by this archive. The existing public flow and volume
telemetry nodes also remain unchanged. The renderer now calculates its own
stamped volume history from the same measured plate displacement to align it
with TF; it no longer consumes the unstamped /dispenser/volume topic.

No runtime calibration changes: restart the renderer after changing flow gain
or stroke. The actual-arm mode requires a dynamic nozzle TF chain. The old
synthetic demo nozzle does not represent real arm movement; prefer the actual
nozzle circle test for regression checking.

## Installation and rollback

Stop test scripts and the combined simulation with Ctrl+C first. This patch
replaces only frosting.py, adds stamped_volume.py and its tests, plus this note.

In the host VM terminal:

```bash
cd ~/workspaces/cake-robot
tar -czf ~/workspaces/dispenser-before-timing-fix-$(date +%Y%m%d-%H%M%S).tar.gz \
  ros2_ws/src/cake_dispenser_control
sudo chown -R "$(id -un):$(id -gn)" ros2_ws/src/cake_dispenser_control
unzip -o ~/workspaces/bead-timing-fix.zip -d .
```

Declare the parameter-service message dependency, preserving other package edits:

```bash
python3 - <<'PY'
from pathlib import Path
p = Path.home() / 'workspaces/cake-robot/ros2_ws/src/cake_dispenser_control/package.xml'
s = p.read_text()
if '<depend>rcl_interfaces</depend>' not in s:
    anchor = '<depend>rclpy</depend>'
    if anchor not in s:
        raise SystemExit('Expected dependency entry not found; no changes made')
    p.write_text(s.replace(anchor, anchor + '\n  <depend>rcl_interfaces</depend>', 1))
PY
```

In the container terminal:

```bash
cd ~/workspaces/cake-robot/ros2_ws
colcon build --symlink-install --packages-select cake_dispenser_control
source install/setup.bash
ros2 launch cake_dispenser_control simulation.launch.py
```

Use exactly one simulation and one frosting node. The new node prints
'Timestamp-synchronized frosting' on startup. An error about a parameter service
means the combined launch's motor or flow node is absent or has failed.

In another container shell:

```bash
source ~/workspaces/cake-robot/ros2_ws/install/setup.bash
python3 ~/workspaces/cake-robot/ros2_ws/src/cake_dispenser_control/cake_dispenser_control/test_drawing_pose.py \
  --ros-args -p use_sim_time:=true -p execute:=true
ros2 service call /dispenser/clear_frosting std_srvs/srv/Trigger '{}'
python3 ~/workspaces/cake-robot/ros2_ws/src/cake_dispenser_control/cake_dispenser_control/test_speed_frosting_circle.py \
  --ros-args -p use_sim_time:=true -p execute:=true -p dispense:=true
```

Compare the bead with the previous run at the same view and scale. Some genuine
thickness variation is expected; this patch addresses timestamp mismatch rather
than hiding real variation. Check that extrusion still stops after the circle
and that the clear service works. Inspect a stationary dot only with a short RPM
command and enough plate travel remaining.

For rollback, stop the simulation and restore frosting.py from the backup, then
rebuild and restart. Keeping the extra helper/test files is harmless while the
old renderer is in use.

## Verification performed

Eight standard-library unit tests passed: volume interpolation, no extrapolation,
duplicate timestamps, retraction, discontinuities, clock resets/gaps, invalid
input and constant-area deposition with repeated asynchronous pose samples.
Python syntax was checked. An offline replay of all 1,649 recorded TF epochs
found bracketing plate data for every epoch, with no history resets.

ROS startup, RViz rendering and improvement on a new run still require testing
inside the course container; offline numerical tests do not establish these.

Run the tests on the VM:

```bash
cd ~/workspaces/cake-robot/ros2_ws
PYTHONPATH=src/cake_dispenser_control python3 -m unittest discover \
  -s src/cake_dispenser_control/test -p test_stamped_volume.py -v
```
