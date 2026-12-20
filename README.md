<div align="center">

# TWIP-Gripper-DSM

**Open-hardware two-wheeled self-balancing robot with a decoupled lifting gripper**

LQR balance control · ArUco visual servoing · Gain-scheduled fuzzy control under payload changes

![License](https://img.shields.io/badge/license-CC%20BY--SA%204.0-lightgrey)
![Controller](https://img.shields.io/badge/controller-NI%20myRIO--1900-blue)
![Firmware](https://img.shields.io/badge/firmware-LabVIEW-yellow)
![Simulation](https://img.shields.io/badge/simulation-MATLAB-orange)
![BOM](https://img.shields.io/badge/BOM-USD%20830.71-green)

<img src="media/figures/assembly.png" width="360" alt="CAD assembly of TWIP-Gripper-DSM">
&nbsp;&nbsp;
<img src="media/photos/build_front.jpg" width="300" alt="Assembled robot">

</div>

---

## Contents

- [Overview](#overview)
- [Results](#results)
- [System architecture](#system-architecture)
- [Repository structure](#repository-structure)
- [Getting started](#getting-started)
- [Hardware](#hardware)
- [Control](#control)
- [Reflections and lessons learned](#reflections-and-lessons-learned)
- [Authors](#authors)
- [License](#license)

## Overview

TWIP-Gripper-DSM is a two-wheeled inverted pendulum (TWIP) that balances on its
wheels while carrying a box with a rack-and-pinion elevator and gripper. It is
meant for light-load transport in narrow corridors and as an open platform for
teaching control and mechatronics. The design follows VDI 2221 / VDI 2206.

| Subsystem | Implementation |
|---|---|
| Real-time control | NI myRIO-1900, deterministic 10 ms loop: complementary filter, LQR with integral action, heading PI |
| Vision | Raspberry Pi 4 + Logitech C270; ArUco marker pose sent to the myRIO over UDP (position-based visual servoing) |
| Lifting | NEMA 17 + TMC2209 driving a module-1.0 rack and pinion |
| Gripper | MG996R servo driving parallel rack-and-pinion jaws |
| Operation | LabVIEW HMI over WiFi |

Two configurations were built and tested:

| | Base version | Payload version |
|---|---|---|
| Mass | 3.5 kg | 4.8 kg (power bank on board) |
| CoM height above the axle | 0.175 m | 0.22 m |
| Mass-length product M·L | 0.68 kg·m | 1.06 kg·m (+55 %) |
| Torque safety factor per motor | 1.7 | 1.1 |
| Balance controller | LQR + integrator + heading PI | Gain-scheduled fuzzy PD (pitch) |

## Results

### Base version (LQR)

- Pitch settling time reduced from 3.9 s (PD) to **1.3 s**.
- **No falls** in 9 pushes, 16 straight legs (pitch RMS 1.1°, mean position error −1.4 cm) and 3 ascents and descents of a 10° ramp.
- Heading error below 1.5°; mean visual positioning error of 5 mm.

<p align="center">
  <img src="media/figures/push_recovery.png" width="48%" alt="Recovery from nine pushes">
  <img src="media/figures/square_path.png" width="48%" alt="Square path tracking">
</p>

<details>
<summary>More results of the base version</summary>

| | |
|---|---|
| <img src="media/figures/step_50cm.png" alt="50 cm step, robot vs simulation"> | <img src="media/figures/ramp_route.png" alt="Route over the 10 degree ramp"> |
| 50 cm step: robot vs. simulation | Route over the 10° ramp |
| <img src="media/figures/controller_comparison_sim.png" alt="Simulated controller comparison"> | <img src="media/figures/performance_indices.png" alt="IAE, ISE and ITAE indices"> |
| Simulated comparison: PD, fuzzy PD, LQR | IAE, ISE and ITAE per disturbance on the robot |

</details>

### Payload version (gain-scheduled fuzzy PD)

With the heavier robot and the raised CoM, the LQR gains saturated the motors.
Four pitch controllers were compared on the robot:

| Controller | Pitch RMS | Time within ±2° | Duty saturation | Longest run without falling |
|---|---|---|---|---|
| LQR | 4.37° | 49.0 % | 20.3 % | 56 s |
| PD | 4.34° | 62.7 % | 11.3 % | 20.6 s |
| Fuzzy PD | 4.01° | 63.0 % | 11.5 % | 25.6 s |
| **Gain-scheduled fuzzy PD** | **2.59°** | **80.1 %** | **6.1 %** | **112.3 s** |

Best run (110 s): pitch RMS **1.0°**, 94.3 % of the time within ±2°, mean duty
10.3 %, and **30 of 30** excursions above 3° recovered (median 0.57 s).

<p align="center">
  <img src="media/figures/payload_controller_comparison.png" width="48%" alt="Controller comparison, payload version">
  <img src="media/figures/payload_110s_run.png" width="48%" alt="110 s run with the gain-scheduled fuzzy PD">
</p>

<p align="center">
  <img src="media/photos/build_rear.jpg" height="320" alt="Payload version, rear view">
  <img src="media/photos/wired_robot.jpg" height="320" alt="Payload version with the power bank and the Raspberry Pi">
</p>

Videos: [balancing with payload](media/videos/payload_balance.mp4) · [elevator and gripper](media/videos/elevator_gripper.mp4)

## System architecture

<p align="center">
  <img src="hardware/diagrams/system_architecture.jpg" width="75%" alt="System architecture: sensing, processing, actuation and energy supply">
</p>

The myRIO closes the balance loop on its own; the Raspberry Pi and the HMI are
read without blocking, so their latency never affects the 10 ms period. More
diagrams: [control loop](hardware/diagrams/control_diagram.pdf),
[TWIP block diagram](hardware/diagrams/block_diagram_twip.pdf),
[gripper block diagram](hardware/diagrams/block_diagram_gripper.pdf) and
[VDI 2206 V-model](hardware/diagrams/vdi_v_model.pdf).

## Repository structure

```
TWIP-Gripper-DSM/
├── hardware/
│   ├── cad/
│   │   ├── inventor/        Autodesk Inventor source (assembly + parts)
│   │   └── stl/             Printable parts (PLA, 0.2 mm layer, 20 % infill)
│   ├── pcb/
│   │   ├── control-board/   Power and signal distribution board: schematic, Gerber, photos
│   │   └── imu-board/       MPU-6050 adapter board: schematic, Gerber
│   ├── diagrams/            Architecture, control loop, block diagrams, V-model
│   └── bom.csv              Bill of materials (USD 830.71)
├── firmware/
│   └── myrio/
│       ├── HMI.lvproj, Main.vi   LabVIEW project (real-time loop + HMI)
│       └── formula-nodes/        Controllers and drivers as Formula Node code
├── simulation/              MATLAB model, robust LQR design, fuzzy control surface
├── docs/
│   ├── assembly.md          Build sequence and wiring
│   ├── design.md            Requirements, component selection, sizing
│   ├── control.md           Estimation, control laws and tuning
│   └── reflections.md       What each team member learned
└── media/                   Figures, photos and videos
```

## Getting started

1. **Build the robot** following [docs/assembly.md](docs/assembly.md). Parts come
   from [hardware/bom.csv](hardware/bom.csv); printable parts are in
   [hardware/cad/stl](hardware/cad/stl); the PCB is ordered from the Gerber files
   in [hardware/pcb](hardware/pcb).
2. **Simulate** in MATLAB: run [simulation/design_lqr.m](simulation/design_lqr.m)
   to obtain the LQR gains and check them on the nonlinear model.
3. **Deploy** [firmware/myrio/HMI.lvproj](firmware/myrio/HMI.lvproj) with LabVIEW
   and the myRIO toolkit. The controller code is in
   [firmware/myrio/formula-nodes](firmware/myrio/formula-nodes): use
   `balance_lqr.c` for the base version or `balance_fuzzy_gs.c` for the payload
   version.
4. **Operate** from the HMI: wait for calibration, stand the robot up, press
   **ARM**, then send advance/turn commands or start a routine.

<p align="center"><img src="media/figures/hmi.jpg" width="70%" alt="LabVIEW HMI"></p>

## Hardware

| Block | Components |
|---|---|
| Processing | NI myRIO-1900, Raspberry Pi 4 Model B |
| Sensing | MPU-6050 (20 Hz DLPF), 1440 cpr wheel encoders, Logitech C270 |
| Traction | 2 × TETRIX TorqueNADO 12 V 60:1, Cytron MDD10A |
| Elevator | NEMA 17 + TMC2209, module-1.0 rack and pinion |
| Gripper | TowerPro MG996R, parallel rack-and-pinion jaws with EVA pads |
| Power | 12 V NiMH battery, 15 A fuse, XL4016 step-down (servo), power bank (Raspberry Pi) |

Details in [hardware/README.md](hardware/README.md) and [docs/design.md](docs/design.md).

## Control

- **State estimation:** complementary filter (α = 0.98) on the MPU-6050, wheel odometry from the FPGA encoders.
- **Base version:** discrete LQR with integral action, K = [1.12, 0.139, 3.5, 0.006], velocity feed-forward, heading PI, wheel mixer and dead-zone compensation. The weights come from Bryson's rule plus a 243-point grid search that minimises the worst-case spectral radius over 45 uncertain plants.
- **Payload version:** PD on pitch (Kp = 0.275 duty/°, Kd = 0.006 duty/(°/s)) whose gains are scaled by fuzzy rules on the error, the rate and the direction of the fall.

Full description in [docs/control.md](docs/control.md).

## Reflections and lessons learned

Each team member wrote what they learned, what frustrated them and what they would
tell someone building a similar robot: [docs/reflections.md](docs/reflections.md).

## Authors

- Giancarlo Cáceres Barrientos
- Alvaro Valentino Gonzalez Llanos
- Gabriel Alexander Huamanchumo Urbina
- Joaquin Augusto Villalba Castro-Cuba

Department of Electronic and Mechatronics Engineering, Universidad de Ingeniería y Tecnología (UTEC), Lima, Peru.

## License

Released under [CC BY-SA 4.0](LICENSE). If you use this work, please cite it as described in [CITATION.cff](CITATION.cff).
