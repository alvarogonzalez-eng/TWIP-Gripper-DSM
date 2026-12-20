# Firmware

The robot runs a single LabVIEW real-time application on the NI myRIO-1900.

| File | Content |
|---|---|
| [`myrio/HMI.lvproj`](myrio/HMI.lvproj) | LabVIEW project (target: myRIO-1900) |
| [`myrio/Main.vi`](myrio/Main.vi) | Real-time loop (10 ms) and operator HMI |
| [`myrio/formula-nodes`](myrio/formula-nodes) | Formula Node code used inside `Main.vi` |

**Requirements:** LabVIEW 2019 SP1 (32-bit), LabVIEW Real-Time and the myRIO 2019
toolkit.

## Formula Nodes

| File | Runs in | Purpose |
|---|---|---|
| `balance_lqr.c` | Balance loop | Base version: estimation, LQR with integral action, heading PI, motion sequencer, odometry |
| `balance_fuzzy_gs.c` | Balance loop | Payload version: same pipeline with a gain-scheduled fuzzy PD on pitch |
| `elevator_level_command.c` | Elevator loop | Turns RAISE / LOWER into a target level (0, 1.5, 3.9, 9.0 cm) |
| `elevator_step_generator.c` | Elevator loop | STEP / DIR / ENN pulses for the TMC2209 |
| `gripper_servo.c` | Elevator loop | MG996R pulse width for OPEN / CLOSE (PWM at 50 Hz) |

Use **one** balance node, depending on the configuration of the robot. The two
balance nodes expect different IMU orientations (see their headers).

### How to use them

1. Create a Formula Node inside the timed loop and paste the code.
2. Create one input terminal for every variable that is read but never assigned,
   and one output terminal for every variable that is assigned.
3. Every variable named `<name>_prev` is the previous value of `<name>`: wire the
   output `<name>` to a shift register and feed it back as `<name>_prev`
   (initial value 0).
4. Wire `bt[14]` to the 14 bytes read from the MPU-6050 register 0x3B, `NR`/`NL` to
   the FPGA encoder counts, and `dR`/`dL` to the PWM duty of each motor.

### Tunable inputs (set from the front panel)

| Input | Typical value | Meaning |
|---|---|---|
| `Ts` | 0.01 s | Loop period |
| `th0` | measured | Pitch of the balance point (deg) |
| `Kff` | 1.86 | Velocity feed-forward (duty per m/s) |
| `Ki_x` | 0.05 | Integral gain of the position loop |
| `Ky`, `Kiy`, `db_y` | — | Heading PI gains and dead band (deg) |
| `v_max`, `a_max`, `w_max` | 0.30 m/s, 0.15 m/s², 45 °/s | Motion limits |
| `Kp_pitch`, `Kd_pitch` | 0.275, 0.006 | Pitch PD gains (payload version) |
| `pitch_mode` | 2 | 0 PD, 1 Sugeno fuzzy PD, 2 gain-scheduled fuzzy PD |
| `pos_on` | 0 | 1 enables the position loop in the payload version |
