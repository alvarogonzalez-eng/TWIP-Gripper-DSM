# Design

The design followed VDI 2221 for the design process and the VDI 2206 V-model
for verification ([diagram](../hardware/diagrams/vdi_v_model.pdf)).

## Requirements

D: demand, W: wish.

| ID | Requirement | Type |
|---|---|---|
| R1 | Keep balance without payload and with the payload at the low and high levels, with the same gains | D |
| R2 | Carry the payload at two repeatable heights | D |
| R3 | Estimate pitch, yaw and wheel motion; record and display pitch, error and control effort | D |
| R4 | Run the balance loop with a deterministic 10 ms period from on-board batteries | D |
| R5 | Locate the box with a camera | D |
| R6 | Keep the CoM close to the wheel axle with a stiff structure | D |
| R7 | Modular construction with commercial or printable parts | W |
| R8 | Reference motion up to 0.30 m/s and 0.15 m/s², in-place turns up to 45 °/s, and a 10° ramp | D |
| R9 | Zero falls; settling time < 3 s within ±1°; position error < 5 cm; heading error < 2°; XY closure < 10 cm; no sustained saturation on the ramp | D |

## Component selection

Each function was scored with a weighted decision matrix (scale 1–5; criteria and
weights derived from the requirements).

| Function | Selected | Score | Runner-up (score) | Decisive reason |
|---|---|---|---|---|
| Processing | myRIO-1900 + Raspberry Pi 4 | 4.50 | Jetson Nano + Teensy (4.05) | FPGA encoder decoding and PWM give a jitter-free 10 ms loop; vision runs on a separate processor |
| IMU | MPU-6050 | 4.75 | MPU-9250 / VN-100 (3.90) | Raw 16-bit data with a 20 Hz DLPF, no magnetometer near the motors |
| Attitude filter | Complementary (α = 0.98) | 4.75 | Madgwick (4.00) | One parameter, negligible cost per period, no static drift |
| Localisation | Logitech C270 + ArUco | 4.45 | RealSense D435 (3.60) | Fiducial pose of the box over USB 2.0 with calibrated intrinsics |
| Traction motors | TETRIX TorqueNADO 60:1 | 4.90 | 12 V 30:1 gearmotor (3.50) | 4.94 N·m stall torque, 1440 cpr encoder, native TETRIX mounting |
| Traction driver | Cytron MDD10A | 4.90 | RoboClaw 2×30 A (4.40) | 10 A continuous per channel, MOSFET bridge, 3.3 V logic |
| Lift actuator | NEMA 17 + TMC2209 | 4.90 | NEMA 17 + DRV8825 (3.60) | StealthChop2 and 1/256 microstepping do not excite the IMU while balancing |
| Lift and gripper | Rack-and-pinion elevator and gripper (MG996R) | 5.00 | Lead-screw elevator (4.05) | Vertical CoM change without horizontal shift; parallel jaws without linkage backlash |

## Mechanical design

**Chassis.** TETRIX MAX aluminium channels plus PLA printed parts. Wheel radius
51.8 mm, track 270 mm. The battery sits at the lowest point to keep the CoM near
the axle.

**Motor sizing.** Each motor must provide

```
τ_req = ½ · [ M·g·L·sin θ_max + M·r·(a_max + g·sin 10°) ]
```

with θ_max = 10° and a_max = 0.15 m/s². Taking a continuous torque of about
1.2 N·m (25 % of the stall torque, the usual thermal derating of brushed
gearmotors):

| Configuration | Mass | CoM height | τ_req per motor | Safety factor |
|---|---|---|---|---|
| No payload | 3.5 kg | 175 mm | 0.69 N·m | 1.7 |
| Payload, low level | 3.8 kg | 163 mm | 0.71 N·m | 1.7 |
| Payload, high level | 3.8 kg | 167 mm | 0.72 N·m | 1.7 |
| Payload version (measured) | 4.8 kg | 220 mm | 1.13 N·m | 1.1 |

The logs confirm the margin of the base version: the mean absolute duty was 13 %
on the ramp route and the 95th percentile was 49 % on straight legs. The small
margin of the payload version explains why the original gains saturated the
motors.

**Elevator.** A NEMA 17 drives a module-1.0, 20-tooth pinion on a vertical rack
guided by two steel rails (0.314 mm per full step divided by the microstepping
factor). It runs in open loop: at start-up the carriage is homed against the lower
stop and the levels are reached by step count.

**Gripper.** An MG996R drives a module-1.5, 16-tooth pinion (pitch radius 12 mm)
that moves two racks with EVA-lined jaws (μs = 0.67). At 5.6 V each jaw applies
6.7 N, against 2.2 N required for the 300 g box. Rated capacity: 0.6 kg (safety
factor 1.5).

<p align="center">
  <img src="../media/figures/com_config_a.png" height="220" alt="CoM without payload">
  <img src="../media/figures/com_config_b.png" height="220" alt="CoM with payload low">
  <img src="../media/figures/com_config_c.png" height="220" alt="CoM with payload high">
</p>
<p align="center"><em>CoM location (orange box) without payload, with the payload low and with the payload high.</em></p>

## Electronics

Three processing levels keep the balance loop independent from the vision
workload:

1. **NI myRIO-1900:** the FPGA decodes the encoders and generates the PWM; the
   real-time processor reads the IMU over I²C, runs estimation and control every
   10 ms, drives the MDD10A, the TMC2209 and the servo, and logs all variables at
   100 Hz.
2. **Raspberry Pi 4:** detects a 40 mm ArUco marker (`DICT_4X4_50`) on the box
   with the C270 (640 × 480) and sends the box pose to the myRIO over UDP at 10 Hz.
   It has its own power bank, isolated from motor transients.
3. **Host PC:** runs the LabVIEW HMI over WiFi (50 ms refresh).

Power: 12 V 3300 mAh NiMH battery → 15 A fuse → control board (screw terminals,
JST connectors, I²C pull-ups, RC filters on the encoder lines, 1000 µF input
capacitor).

<p align="center">
  <img src="../media/figures/visual_servoing_robot.png" height="260" alt="Raspberry Pi, camera and the ArUco-marked box">
</p>
