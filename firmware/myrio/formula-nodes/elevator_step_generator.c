// =============================================================================
// elevator_step_generator.c  -  TWIP-Gripper-DSM
// LabVIEW Formula Node. STEP/DIR pulse generator for the TMC2209 driver of the
// NEMA 17 elevator motor (rising-edge STEP). Call it once per tick of the
// elevator loop; it never blocks. ENN is active low.
//
// The pulse half-period is half_period_ticks loop ticks (>= 1). A pulse that
// has started is always completed before DIR changes or the motor stops.
//
// Inputs  (I32): enable, homed, max_steps, height_steps, target_steps, motion,
//                stop, half_period_ticks, dir_up, step_prev, dir_prev, enn_prev,
//                wait_prev
// Outputs      : step, dir, enn (convert to Boolean for the Digital Output VI),
//                height_next, wait (I32), elevator_state (I32), height_cm (DBL)
// =============================================================================

int32 elevator_state;
float64 height_cm;
step = 0;
dir = dir_prev;
enn = 1;                                         // driver disabled by default
height_next = height_steps;
wait = 0;

if (enable != 0 && homed != 0 && max_steps > 0 &&
    height_steps >= 0 && height_steps <= max_steps && half_period_ticks >= 1) {
    enn = 0;
    if (stop == 0 && (motion == 1 || motion == -1) &&
        target_steps >= 0 && target_steps <= max_steps &&
        ((motion == 1 && height_steps < target_steps) ||
         (motion == -1 && height_steps > target_steps))) {
        if (step_prev != 0) {
            // finish the high phase before touching DIR
            if (wait_prev > 0) { step = 1; wait = wait_prev - 1; }
            else wait = half_period_ticks - 1;
        } else if (enn_prev != 0 ||
                   (motion == 1 && dir_prev != dir_up) ||
                   (motion == -1 && dir_prev == dir_up)) {
            // set DIR and wait one half-period before the first pulse
            if (motion == 1) dir = dir_up;
            else dir = 1 - dir_up;
            wait = half_period_ticks - 1;
        } else if (wait_prev > 0) {
            wait = wait_prev - 1;
        } else {
            step = 1;                            // new pulse: count one step
            height_next = height_steps + motion;
            wait = half_period_ticks - 1;
        }
    } else if (step_prev != 0 && wait_prev > 0 && stop == 0) {
        // target reached: complete the width of the last pulse
        step = 1;
        wait = wait_prev - 1;
    } else if (step_prev != 0) {
        wait = half_period_ticks - 1;
    } else if (wait_prev > 0) {
        wait = wait_prev - 1;
    }
}

// Indicators, computed after the step count was updated in this tick
if (height_next <= 0) height_cm = 0.0;
else if (height_next <= 271) height_cm = 1.5*height_next/271.0;
else if (height_next <= 636) height_cm = 1.5 + 2.4*(height_next - 271)/365.0;
else if (height_next < 1000) height_cm = 3.9 + 5.1*(height_next - 636)/364.0;
else height_cm = 9.0;

if (homed == 0) elevator_state = 7;
else if (enn != 0 || stop != 0 || target_steps < 0 || target_steps > max_steps)
    elevator_state = 6;
else if (motion == 1 && height_next < target_steps) elevator_state = 1;
else if (motion == -1 && height_next > target_steps) elevator_state = 2;
else if (height_next == 0) elevator_state = 0;
else if (height_next == 271) elevator_state = 3;
else if (height_next == 636) elevator_state = 4;
else if (height_next == 1000) elevator_state = 5;
else elevator_state = 6;
