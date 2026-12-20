# Assembly

> **Safety.** The NiMH battery can deliver high short-circuit currents. Keep it
> disconnected and the 15 A fuse out while assembling. The rack, pinion and jaws
> are pinch points. Test with the wheels off the ground, and tether the robot
> during the first balancing attempts.

Parts: [`hardware/bom.csv`](../hardware/bom.csv) · Printable parts:
[`hardware/cad/stl`](../hardware/cad/stl) · CAD reference:
[`hardware/cad/inventor`](../hardware/cad/inventor)

<p align="center">
  <img src="../media/photos/build_front.jpg" height="300" alt="Front view">
  <img src="../media/photos/build_rear.jpg" height="300" alt="Rear view">
</p>

## 1. Print the parts

Print every file in `hardware/cad/stl` in PLA (0.2 mm layer, 20 % infill). Check
that the racks and pinions mesh without binding before assembling.

## 2. Chassis and drivetrain

1. Build the base frame with TETRIX MAX aluminium channels joined by small
   brackets. Use at least two screws per joint for rigidity.
2. Mount both TorqueNADO motors with the standard TETRIX motor mounts and hubs.
3. Check that both shafts are coaxial, then fit the wheels.

## 3. Elevator and NEMA 17

1. Fix the NEMA 17 to the printed mount (`nema17_mount.stl`).
2. Build the elevator frame with TETRIX parts and couple it to the left and right
   vertical guide shafts with the printed brackets
   (`elevator_guide_joint_left/right.stl`).
3. Fit the rack, the module-1.0 pinion and the lower stop.
4. Move the carriage by hand over the full travel. It must slide without binding.

## 4. Gripper

1. Attach the gripper to the carriage with the adapter (`gripper_elevator_joint.stl`
   and its cover).
2. Mount the MG996R, the module-1.5 pinion (16 teeth), the racks and the jaws
   (`gripper_jaw_left/right.stl`) with EVA foam pads.
3. Check that both jaws close symmetrically.

## 5. Power and drivers

1. Secure the battery on a 6 × 2 base plate with vertical standoffs, at the lowest
   point of the frame to keep the CoM near the axle.
2. Mount the printed tray (`hbridge_pcb_case.stl`) directly above it to hold the
   control PCB and the MDD10A.
3. Mount the step-down converter in its bracket (`step_down_case.stl`) next to the
   drive motors.

## 6. Control PCB

1. Order the board from [`hardware/pcb/control-board/gerber.zip`](../hardware/pcb/control-board/gerber.zip)
   and solder the components listed in the BOM.
2. The board is plug and play: every module (IMU, encoders, MDD10A, TMC2209, servo)
   connects through a keyed JST connector with colour-coded wires.

<p align="center">
  <img src="../hardware/pcb/control-board/layout.jpg" height="260" alt="Bare PCB">
  <img src="../hardware/pcb/control-board/assembled.jpg" height="260" alt="Assembled PCB">
</p>

## 7. Power wiring

1. Connect the battery, through the fuse holder (fuse removed), to the external
   terminal block. Bridge its holes to obtain several 12 V points.
2. All power elements (MDD10A, TMC2209, myRIO) run at 12 V.
3. Feed the step-down converter from one 12 V point and bring its output back to two
   terminals marked 5 V.
4. With no servo connected, set the converter output to 5.6 V with a multimeter.
5. Take the servo supply from the 5 V terminals.

<p align="center"><img src="../media/photos/power_terminal_block.jpg" height="280" alt="Power terminal block"></p>

## 8. Electronics and camera

1. Mount the IMU on the central axis of the chassis, in its case (`imu_case.stl`),
   with X forward, Y to the left and Z up (this is the orientation expected by
   `balance_fuzzy_gs.c`; `balance_lqr.c` expects X left, Y forward, Z down).
2. Fix the myRIO on the top deck.
3. Fasten the Raspberry Pi 4, its power bank and the webcam to the frame
   (`powerbank_rpi4_camera_case.stl`). The power bank is the only supply of the
   Raspberry Pi, which keeps it isolated from motor transients.
4. Connect the Raspberry Pi to the myRIO over the network (UDP).
5. Check polarity and continuity, then insert the fuse.

<p align="center"><img src="../media/photos/wired_robot.jpg" height="320" alt="Fully wired robot"></p>

## 9. Software

1. Deploy [`firmware/myrio/HMI.lvproj`](../firmware/myrio/HMI.lvproj) with LabVIEW
   2019 SP1 (32-bit) and the myRIO 2019 toolkit.
2. Paste the Formula Node code for your configuration (see
   [`firmware/README.md`](../firmware/README.md)).

## 10. Bench checks (wheels in the air)

- Motor directions and encoder signs: a positive duty must give positive counts on
  **both** wheels.
- IMU signs: tilt the robot slowly and check on the HMI inclination gauge that the
  pitch and the pitch rate change with the same sign. If the IMU is mounted in
  another orientation, change the axis signs at the top of the Formula Node.
- Elevator homing and travel, servo open/close range.

## 11. Operation

1. Connect to the robot network, switch on the myRIO and open the HMI.
2. With the robot lying down, wait until calibration ends (gyro bias and elevator homing).
3. Stand the robot up, press **ARM** and release it once the balancing LED is on.
4. Send advance/turn commands or start a routine (square, circle, figure eight).
   Limits: 0.30 m/s, 0.15 m/s², 45 °/s.
5. Keep the battery above 13.2 V. Below 10 V the myRIO resets.
6. To shut down: press **STOP**, hold the robot, lower the elevator, remove the fuse.
