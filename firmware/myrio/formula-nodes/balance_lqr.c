// =============================================================================
// balance_lqr.c  -  TWIP-Gripper-DSM, base version (3.5 kg)
// LabVIEW Formula Node, NI myRIO-1900 real-time target, Timed Loop Ts = 10 ms.
//
// Pipeline: IMU decoding -> gyro bias calibration -> complementary filter ->
//           wheel odometry -> safety latch -> motion sequencer -> trapezoidal
//           position profile -> LQR with integral action -> heading PI ->
//           wheel mixer with dead-zone compensation -> 2D odometry.
//
// Conventions
//   * Internal longitudinal frame: +x points to the REAR of the robot
//     (x_f = -x is the forward displacement).
//   * Heading psi is positive counter-clockwise. Angles in deg, rates in deg/s.
//   * Every variable named <name>_prev is a shift register holding <name> from
//     the previous iteration (initial value 0).
//
// MPU-6050 (base mounting: X left, Y forward, Z down): 0x1B = 0x08 (+-500 deg/s), 0x1A = 0x04 (DLPF 20 Hz),
// 14 bytes read from 0x3B: AX AY AZ TEMP GX GY GZ (big-endian int16).
// Forward acceleration = AY, vertical = AZ, pitch rate = GX, yaw rate = GZ.
//
// Inputs  : bt[14], NR, NL (encoder counts), Ts, th0, arm, heading_on, reset_odo,
//           Kff, Ki_x, Ky, Kiy, db_y, w_max, v_max, a_max,
//           seq_stop, run_advance, run_turn, run_routine, advance_cm, turn_deg,
//           routine (1 square, 2 circle, 3 back-and-forth, 4 figure eight), size_cm
// Outputs : dR, dL (PWM duty, -1..1), pitch, pitch_rate, pitch_err, x, xd, x_f,
//           yaw_gyro, yaw_enc, uc, ud, ready, active, fallen, busy, done,
//           Xo, Yo (odometry), Xr, Yr (reference path), e_xy [cm]
// =============================================================================

float64 sa, sv, sg, sz, sH, N_cal, alpha, alpha_x, r, b, kc;
float64 Klx, Klt, Klv, Klw, ang_max, udz, ub;
float64 acc_fwd, acc_up, gyro_raw, gyroz_raw, pitch_acc, phiR, phiL, wR, wL, th, xd_raw;
float64 x_goal, rx, v_des, ex, ev, ep, ed, epr, dpr, yaw_goal, ud0, lim, uR, uL;
float64 ds, pr, wz;
float64 ds_step, dyaw_step, advanced_m, fraction, v_lim, ds_ref, ang_ref;
int32 load_step;

// 0. Constants -----------------------------------------------------------------
sa = 1;  sv = -1;  sg = -1;  sz = -1;    // axis signs for the base IMU mounting
sH = -1;                                 // heading actuation sign
N_cal = 200;                             // samples used for gyro bias (2 s)
alpha = 0.98;                            // complementary filter weight (tau ~ 0.49 s)
alpha_x = 0.2;                           // EMA on wheel speed
r = 0.0518;  b = 0.270;                  // wheel radius and track width [m]
kc = 6.283185307/1440;                   // rad per encoder count (1440 cpr)
Klx = 1.12;  Klt = 0.139;  Klv = 3.5;  Klw = 0.006;   // LQR gains [duty/m, duty/deg, duty/(m/s), duty/(deg/s)]
ang_max = 20;                            // fall detection threshold [deg]
udz = 0.03;  ub = 0.05;                  // motor dead zone and linear blend width

// 1. IMU decoding -----------------------------------------------------------------
acc_fwd   = bt[2]*256  + bt[3];   if (acc_fwd   > 32767) acc_fwd   = acc_fwd   - 65536;
acc_up    = bt[4]*256  + bt[5];   if (acc_up    > 32767) acc_up    = acc_up    - 65536;
gyro_raw  = bt[8]*256  + bt[9];   if (gyro_raw  > 32767) gyro_raw  = gyro_raw  - 65536;
gyroz_raw = bt[12]*256 + bt[13];  if (gyroz_raw > 32767) gyroz_raw = gyroz_raw - 65536;
pitch_acc = 57.29578*atan2(sa*acc_fwd, sv*acc_up);

// 2. Gyro bias calibration, complementary filter and gyro heading ----------------
if (cal_count_prev < N_cal) {
    cal_count = cal_count_prev + 1;
    bias_sum  = bias_sum_prev  + gyro_raw;
    biasz_sum = biasz_sum_prev + gyroz_raw;
    pitch = pitch_acc;  pitch_rate = 0;  wz = 0;  yaw_gyro = 0;  ready = 0;
} else {
    cal_count = cal_count_prev;  bias_sum = bias_sum_prev;  biasz_sum = biasz_sum_prev;
    pitch_rate = sg*(gyro_raw - bias_sum/N_cal)/65.5;                       // deg/s
    pitch = alpha*(pitch_prev + pitch_rate*Ts) + (1 - alpha)*pitch_acc;     // deg
    wz = sz*(gyroz_raw - biasz_sum/N_cal)/65.5;                             // deg/s
    yaw_gyro = yaw_gyro_prev + wz*Ts;                                       // deg
    ready = 1;
}
pitch_err = pitch - th0;

// 3. Wheel odometry (internal frame) ------------------------------------------------
phiR = kc*NR;  phiL = kc*NL;
wR = kc*(NR - NR_prev)/Ts;  wL = kc*(NL - NL_prev)/Ts;
th = pitch_err/57.29578;
x = r*(0.5*(phiR + phiL) + th);                          // m
xd_raw = r*(0.5*(wR + wL) + pitch_rate/57.29578);        // m/s
xd = xd_prev + alpha_x*(xd_raw - xd_prev);
yaw_enc = 57.29578*r*(phiR - phiL)/b;                    // deg, for comparison only

// 4. Safety: a fall stays latched until the robot is disarmed ----------------------
fallen = fallen_prev;
if (arm == 0) fallen = 0;
if (abs(pitch_err) > ang_max) fallen = 1;
if (ready != 0 && arm != 0 && fallen == 0) active = 1; else active = 0;

// 4b. Motion sequencer: single advance, single turn, or a routine ------------------
routine_act = routine_act_prev;  size_m = size_m_prev;  step = step_prev;
n_steps = n_steps_prev;  action = action_prev;  done = done_prev;
still_time = still_time_prev;  dx_seq = dx_seq_prev;  yaw_target = yaw_target_prev;
ds_step = 0;  dyaw_step = 0;  load_step = 0;  v_lim = v_max;

if (active == 0 || heading_on == 0 || seq_stop != 0) {
    routine_act = 0; step = 0; n_steps = 0; action = 0; done = 0; still_time = 0;
    dx_seq = 0;
    if (active != 0) dx_seq = x_arm_prev - x;
    yaw_target = 0;
    if (active != 0 && heading_on != 0) yaw_target = yaw_gyro - yaw_arm_prev;
} else if (action_prev == 0) {
    if ((run_advance != 0) + (run_turn != 0) + (run_routine != 0) == 1) {
        if (run_advance != 0 || run_turn != 0) {
            routine_act = 0; step = 1; n_steps = 1; load_step = 1;
            if (run_advance != 0) ds_step = advance_cm/100.0;
            else dyaw_step = turn_deg;
        } else if (routine >= 1 && routine <= 4 && size_cm > 0) {
            routine_act = routine; size_m = size_cm/100.0; step = 1; load_step = 1;
            if (routine_act == 1) n_steps = 8;
            else if (routine_act == 2) n_steps = 1;
            else n_steps = 2;
        }
    }
} else {
    // A step ends after the robot stays 0.5 s still at its target
    if (abs(x_arm_prev - x - dx_seq) <= 0.02 &&
        abs(yaw_arm_prev + yaw_target - yaw_gyro) <= 2 &&
        abs(xd) <= 0.03 && abs(wz) <= 3 &&
        abs(x_arm_prev - x_ref_prev - dx_seq) <= 0.001 &&
        abs(v_ref_prev) < 0.02 && abs(yaw_ref_prev - yaw_arm_prev - yaw_target) <= 0.2)
        still_time = still_time_prev + Ts;
    else still_time = 0;
    if (still_time >= 0.5) {
        still_time = 0;
        if (step < n_steps) { step = step + 1; load_step = 1; }
        else { action = 0; done = 1; }
    }
}
if (load_step != 0) {
    if (routine_act == 1) {                       // square: side, 90 deg turn, ...
        if (step == 1 || step == 3 || step == 5 || step == 7) ds_step = size_m;
        else dyaw_step = 90;
    } else if (routine_act == 2 || routine_act == 4) {   // circle / figure eight
        ds_step = 6.283185307*size_m;
        dyaw_step = 360;
        if (step == 2) dyaw_step = -360;
    } else if (routine_act == 3) {                // forward and back
        ds_step = size_m;
        if (step == 2) ds_step = -size_m;
    }
    dx_seq = dx_seq + ds_step;
    yaw_target = yaw_target + dyaw_step;
    action = 1;
    if (dyaw_step != 0) action = 2;
    if (ds_step != 0 && dyaw_step != 0) action = 3;
    done = 0; still_time = 0;
}
yaw_seq = yaw_target;
if (action == 3) {                                // arc: heading follows the distance travelled
    advanced_m = x_arm_prev - x_ref_prev;
    fraction = min(max((dx_seq - advanced_m)/(6.283185307*size_m), 0), 1);
    if (step == 1) yaw_seq = yaw_target - 360*fraction;
    else yaw_seq = yaw_target + 360*fraction;
    v_lim = min(v_max, size_m*w_max/57.29578);
}
busy = 0;
if (action != 0) busy = 1;

// 5. Trapezoidal position profile (dx_seq > 0 = forward) ---------------------------
if (active == 0) {
    x_arm = x;  x_ref = x;  v_ref = 0;
} else {
    x_arm = x_arm_prev;
    x_goal = x_arm - dx_seq;
    rx = x_goal - x_ref_prev;
    v_des = sign(rx)*min(v_lim, sqrt(1.8*a_max*abs(rx)));
    v_ref = v_ref_prev + min(max(v_des - v_ref_prev, -a_max*Ts), a_max*Ts);
    x_ref = x_ref_prev + Ts*v_ref;
    if (abs(rx) < 0.001 && abs(v_ref) < 0.02) { x_ref = x_goal;  v_ref = 0; }
}

// 6. LQR with velocity feed-forward and integral action ----------------------------
ex = x - x_ref;
ev = xd - v_ref;
uc = Klx*ex + Klt*pitch_err + Klv*ev + Klw*pitch_rate + Kff*v_ref + xi_prev;
xi = xi_prev;
if (active == 0) xi = 0;
else if (abs(uc) < 0.95)                          // anti-windup: freeze near saturation
    xi = min(max(xi_prev + Ts*Ki_x*(Klx*ex + Klv*ev), -0.5), 0.5);
uc = min(max(uc, -1), 1);
if (active == 0) uc = 0;

// 7. Heading PI with dead band and rate-limited reference --------------------------
if (heading_on != 0 && active != 0) {
    yaw_arm = yaw_arm_prev;
    yaw_goal = yaw_arm + yaw_seq;
    epr = yaw_goal - yaw_ref_prev;
    dpr = min(max(epr, -w_max*Ts), w_max*Ts);
    yaw_ref = yaw_ref_prev + dpr;
    ep = yaw_ref - yaw_gyro;
    ed = sign(ep)*max(abs(ep) - db_y, 0);
    ud0 = Ky*ed + yaw_int_prev;
    lim = min(0.3, 1 - abs(uc));                  // balance has priority over heading
    ud = min(max(ud0, -lim), lim);
    if (abs(ep) >= db_y && ud == ud0 && abs(dpr) < 0.01)
        yaw_int = min(max(yaw_int_prev + Ts*Kiy*ed, -0.15), 0.15);
    else yaw_int = yaw_int_prev;
    ud = sH*ud;
} else {
    ud = 0;  yaw_int = 0;  yaw_ref = yaw_gyro;  yaw_arm = yaw_gyro;
}

// 8. Wheel mixer and dead-zone compensation (linear blend below ub) ----------------
uR = uc + ud;  uL = uc - ud;
if (abs(uR) >= ub) dR = (udz + (1 - udz)*abs(uR))*sign(uR);
else dR = uR*(udz + (1 - udz)*ub)/ub;
if (abs(uL) >= ub) dL = (udz + (1 - udz)*abs(uL))*sign(uL);
else dL = uL*(udz + (1 - udz)*ub)/ub;

// 9. 2D odometry (world frame: X forward at calibration, Y left) -------------------
x_f = -x;
if (reset_odo != 0 || ready == 0) { Xo = 0;  Yo = 0; }
else {
    ds = -(x - x_prev);
    pr = (yaw_gyro - 0.5*wz*Ts)/57.29578;
    Xo = Xo_prev + ds*cos(pr);
    Yo = Yo_prev + ds*sin(pr);
}

// 10. Ideal reference path and tracking error ---------------------------------------
if (reset_odo != 0 || ready == 0) { Xr = 0; Yr = 0; }
else if (active == 0) { Xr = Xo; Yr = Yo; }
else {
    ds_ref = x_ref_prev - x_ref;
    ang_ref = 0.5*(yaw_ref_prev + yaw_ref)/57.29578;
    Xr = Xr_prev + ds_ref*cos(ang_ref);
    Yr = Yr_prev + ds_ref*sin(ang_ref);
}
e_xy = 100*sqrt((Xo - Xr)*(Xo - Xr) + (Yo - Yr)*(Yo - Yr));    // cm
