// =============================================================================
// elevator_level_command.c  -  TWIP-Gripper-DSM
// LabVIEW Formula Node. Turns the HMI RAISE / LOWER buttons into a target
// height for the rack-and-pinion elevator. The elevator has four levels
// measured on the rail: 0, 271, 636 and 1000 steps (0, 1.5, 3.9 and 9.0 cm).
//
// raise and lower are one-iteration pulses (buttons set to "Latch When Released").
// The origin and the initial target are 0; max_steps must be 1000.
//
// Inputs  (I32): raise, lower, stop, height_steps, target_prev, max_steps,
//                enable, homed (from elevator_step_generator)
// Outputs      : target_steps (I32), motion (I32: +1 up, -1 down, 0 hold),
//                elevator_state (I32), height_cm (DBL)
//
// elevator_state: 0 bottom, 1 rising, 2 lowering, 3 level 1, 4 level 2,
//                 5 top, 6 fault / stopped, 7 not homed
// =============================================================================

int32 elevator_state;
float64 height_cm;
target_steps = target_prev;
motion = 0;

if (stop != 0 || (raise != 0 && lower != 0) ||
    height_steps < 0 || height_steps > max_steps || max_steps < 1000) {
    target_steps = height_steps;                 // hold the current position
} else {
    if (raise != 0) {                            // go to the next level up
        if (target_prev < 271) target_steps = 271;
        else if (target_prev < 636) target_steps = 636;
        else target_steps = 1000;
    } else if (lower != 0) {                     // go to the next level down (lowest: 271)
        if (target_prev > 636) target_steps = 636;
        else if (target_prev > 271) target_steps = 271;
    }
    if (target_steps > height_steps) motion = 1;
    else if (target_steps < height_steps) motion = -1;
}

// Height in cm, interpolated between the levels measured on the rail
if (height_steps <= 271)
    height_cm = 1.5*height_steps/271.0;
else if (height_steps <= 636)
    height_cm = 1.5 + 2.4*(height_steps - 271)/365.0;
else
    height_cm = 3.9 + 5.1*(height_steps - 636)/364.0;
height_cm = min(max(height_cm, 0.0), 9.0);

if (homed == 0) elevator_state = 7;
else if (stop != 0 || enable == 0 || max_steps < 1000 ||
         height_steps < 0 || height_steps > max_steps ||
         (raise != 0 && lower != 0)) elevator_state = 6;
else if (motion > 0) elevator_state = 1;
else if (motion < 0) elevator_state = 2;
else if (height_steps == 0) elevator_state = 0;
else if (height_steps == 271) elevator_state = 3;
else if (height_steps == 636) elevator_state = 4;
else if (height_steps == 1000) elevator_state = 5;
else elevator_state = 6;
