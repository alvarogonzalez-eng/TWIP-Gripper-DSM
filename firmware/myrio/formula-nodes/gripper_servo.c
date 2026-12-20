// =============================================================================
// gripper_servo.c  -  TWIP-Gripper-DSM
// LabVIEW Formula Node. Commands the MG996R servo that drives the
// rack-and-pinion jaws. The output feeds a PWM Express VI running at 50 Hz.
// The servo keeps its last command; pulse_us_prev is a DBL shift register
// initialised to 0 (no pulse until the first valid command).
//
// Inputs  : enable, stop, open, close (I32, 0/1), us_open, us_closed (DBL, us),
//           pulse_us_prev (DBL)
// Outputs : pulse_us (DBL), servo_duty (DBL, 0..1), gripper_state (I32:
//           0 idle, 1 open, 2 closed, 3 other)
// =============================================================================

int32 gripper_state;
pulse_us = pulse_us_prev;
if (enable != 0 && stop == 0) {
    if (open != 0 && close == 0 && us_open >= 1000 && us_open <= 2000)
        pulse_us = us_open;
    if (close != 0 && open == 0 && us_closed >= 1000 && us_closed <= 2000)
        pulse_us = us_closed;
}
servo_duty = pulse_us/20000.0;                   // 20 ms period

gripper_state = 0;
if (pulse_us > 0) {
    if (pulse_us == us_open) gripper_state = 1;
    else if (pulse_us == us_closed) gripper_state = 2;
    else gripper_state = 3;
}
