# Hardware

| Folder / file | Content |
|---|---|
| [`bom.csv`](bom.csv) | Bill of materials, 30 lines, USD 830.71 (international reference prices, Nov 2026) |
| [`cad/inventor`](cad/inventor) | Autodesk Inventor source: main assembly and every part |
| [`cad/stl`](cad/stl) | Printable parts |
| [`pcb/control-board`](pcb/control-board) | Power and signal distribution board for the myRIO: schematic, Gerber, component list, photos |
| [`pcb/imu-board`](pcb/imu-board) | Small adapter board for the MPU-6050: schematic, Gerber |
| [`diagrams`](diagrams) | System architecture, control loop, block diagrams and VDI 2206 V-model |

## CAD

Open `cad/inventor/Main Assembly/TWIP_Gripper_Assembly.iam` with Autodesk
Inventor. The assembly finds its parts through the folder layout, so keep the
folders as they are. TETRIX parts (channels, brackets, wheels, fasteners, motor)
use the manufacturer's names.

Some custom part files keep their original Spanish names, because renaming them
would break the references inside the assembly:

| Inventor file | Part |
|---|---|
| `Cases/bloque carga.ipt`, `Cases/Tapa de bloque de carga.ipt` | Payload block and lid |
| `Cases/Case_Power_RB4.ipt` | Power bank, Raspberry Pi 4 and camera case |
| `Cases/case_step.ipt` | Step-down converter case |
| `Cases/placaph.ipt` | H-bridge and PCB tray |
| `Cases/soportenimu.ipt` | IMU mount |
| `Gripper and Elevator/base_pose50.ipt` | Gripper base |
| `Gripper and Elevator/pinon_pose50.ipt` | Gripper pinion (module 1.5, 16 teeth) |
| `Gripper and Elevator/slider_der_pose50.ipt`, `slider_izq_pose50.ipt` | Right and left jaws |
| `Gripper and Elevator/tapa_pose50.ipt` | Gripper cover |
| `Gripper and Elevator/Rack Bushing - derecha.ipt`, `- izquierda.ipt` | Right and left rack bushings |
| `Gripper and Elevator/UnionGripperV2.ipt`, `TapaUnionGripperV2.ipt` | Gripper-to-elevator joint and cover |
| `Gripper and Elevator/NEMA17MountingLBracket - editado.ipt` | NEMA 17 mount |

### Printable parts (`cad/stl`)

PLA, 0.2 mm layer height, 20 % infill.

| File | Part |
|---|---|
| `gripper_jaw_left.stl`, `gripper_jaw_right.stl` | Gripper jaws |
| `gripper_mount_lower.stl`, `gripper_mount_upper.stl` | Gripper supports |
| `gripper_elevator_joint.stl`, `gripper_elevator_joint_cover.stl` | Joint between gripper and elevator carriage |
| `elevator_guide_joint_left.stl`, `elevator_guide_joint_right.stl` | Brackets between the elevator and its guide shafts |
| `nema17_mount.stl` | Elevator motor mount |
| `imu_case.stl` | IMU case |
| `hbridge_pcb_case.stl` | Tray for the MDD10A and the control PCB |
| `step_down_case.stl` | Step-down converter case |
| `powerbank_rpi4_camera_case.stl` | Power bank, Raspberry Pi 4 and camera case |
| `payload_block.stl`, `payload_block_lid.stl` | Test payload (box gripped by the robot) |

## PCB

Both boards were drawn in EasyEDA. Order them by uploading `gerber.zip` to any
PCB service (2 layers, FR4). The control board components are listed in
[`pcb/control-board/components.csv`](pcb/control-board/components.csv).

The section titles in the control board schematic are in Spanish:

| Schematic label | Meaning |
|---|---|
| Pines NI myRIO 1900 | myRIO MXP connectors |
| Alimentación y Pines Extra | Power input and spare pins |
| ENCODERS DE MOTORES | Motor encoders |
| UART CON RASPBERRY | Serial link to the Raspberry Pi |
| SALIDA A NEMA17 / A MDD10A PUENTE H / A SERVOMOTOR | Outputs to the NEMA 17, the MDD10A H-bridge and the servo |
| I2C CON SENSOR | I²C IMU connector (an MPU-6050 is used) |
| BORNERA | Screw terminal block |
| Batería de 12V | 12 V battery |
| 5V externos se cablean directo al servo | External 5 V is wired straight to the servo |

## Wiring summary

- **Sensors:** plug and play. Every module connects to the control board through a
  keyed JST connector with colour-coded wires.
- **Power:** battery → fuse → external terminal block (bridged to give several 12 V
  points). MDD10A, TMC2209 and myRIO run at 12 V. The XL4016 step-down converter
  supplies 5.6 V to the servo terminals.
- **Raspberry Pi:** powered only by its own power bank, linked to the myRIO over
  the network (UDP).

Step-by-step instructions: [`docs/assembly.md`](../docs/assembly.md).
