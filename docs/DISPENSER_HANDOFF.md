# Dispenser notes
The dispenser turns on while drawing and off before the arm lifts or moves between strokes. Simulation shows the plate moving and frosting appearing in RViz. The real dispenser uses an Arduino and DRV8825 connected over USB.
Files
Meshes and joints are in cake_dispenser_description.

In cake_dispenser_control:
- motor.py moves the simulated plate.
- flow.py estimates how much icing comes out.
- frosting.py displays the icing.
- dispenser_client.py lets the drawing code control dispensing.
Settings are in config/dispenser.yaml. Old test scripts are in examples/.
Mounting
These are the current mounting values, in meters and radians:
dispenser_xyz: [0.080, 0.0, 0.130]
dispenser_rpy: [0.0, -1.57079632679, 0.0]
nozzle_xyz: [0.00525, 0.0, 0.0]

The dispenser position is relative to end_effector_link. The nozzle position is relative to the dispenser’s CAD origin. Update these if the physical mount changes.
Simulation
Send RPM to /dispenser/motor_rpm. Positive pushes the plate, zero stops it, and negative retracts it. Commands need to keep coming or the motor stops automatically.

The simulated plate has 57 mm of travel. The flow estimate still needs calibration with real icing.
- /dispenser/clear_frosting clears the frosting display.
- /dispenser/stop stops dispensing. It does not stop the arm.
Real dispenser
Arduino firmware is in cake_moveit/firmware/icing_stepper/icing_stepper.ino.

Wiring uses STEP pin 2 and DIR pin 5. The code assumes 1/32 microstepping and an 8 mm screw lead.

For the longer dispenser, use 68 mm travel in the firmware after checking the available travel. The ROS settings are:
icing_backend: serial
serial_port: /dev/ttyACM0
plunger_speed_mm_s: 1.5

The Arduino stays still at startup and stops if communication is lost. Stopping does not retract the plate. Its travel counter resets when the board resets, so the plate needs to start from the correct position.

USB communication has been checked. Motor movement and actual icing flow still need checking.
