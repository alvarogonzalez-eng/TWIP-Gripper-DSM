// =============================================================================
// balance_fuzzy_gs.c  -  TWIP-Gripper-DSM, payload version (4.8 kg, CoM 0.22 m)
// LabVIEW Formula Node, NI myRIO-1900 real-time target, Timed Loop Ts = 10 ms.
//
// Same structure as balance_lqr.c, but the pitch loop is a PD whose gains are
// scheduled by fuzzy rules. Raising the centre of mass by 55 % (M*L) made the
// LQR gains saturate the motors; the scheduled PD keeps the duty low near the
// upright position and adds gain only while the robot is falling away.
//
// pitch_mode  0 = fixed PD
//             1 = Sugeno fuzzy PD (gains shaped by |e| and |de|)
//             2 = gain-scheduled fuzzy PD (final controller)
// pos_on      0 = pitch loop only (configuration used in the validation runs)
//             1 = add the longitudinal position/velocity loop
//
// Final gains: Kp_pitch = 0.275 duty/deg, Kd_pitch = 0.006 duty/(deg/s).
//
// Conventions as in balance_lqr.c (+x to the rear, psi counter-clockwise,
// <name>_prev = shift register).
//
// MPU-6050 (payload mounting: X forward, Y left, Z up): 0x1B = 0x08 (+-500 deg/s),
// 0x1A = 0x04 (DLPF 20 Hz), 14 bytes from 0x3B. Forward acceleration = AX,
// vertical = AZ, pitch rate = GY, yaw rate = GZ.
//
// Inputs  : as balance_lqr.c, plus pitch_mode, pos_on, Kp_pitch, Kd_pitch
// Outputs : as balance_lqr.c, plus uP, uD, u_pitch, uc_long (logging)
// =============================================================================

float64 sa, sv, sg, sz, sH, N_cal, alpha, alpha_x, r, b, kc;
float64 Klx, Klv, ang_max, udz, ub;
float64 acc_fwd, acc_up, gyro_raw, gyroz_raw, pitch_acc, phiR, phiL, wR, wL, th, xd_raw;
float64 x_goal, rx, v_des, ex, ev, ep, ed, epr, dpr, yaw_goal, ud0, lim, uR, uL;
float64 ds, pr, wz;
float64 ds_step, dyaw_step, advanced_m, fraction, v_lim, ds_ref, ang_ref;
float64 mp, md, en, gn, ae, ag, shape_p, shape_d, phase;
float64 e_pos, e_neg, g_pos, g_neg, w_dir, risk, away, zone, rule_slow, rule_fast;
int32 load_step;

// 0. Constants -----------------------------------------------------------------
sa = 1;  sv = 1;  sg = -1;  sz = 1;      // axis signs for the payload IMU mounting
sH = -1;
N_cal = 200;  alpha = 0.98;  alpha_x = 0.2;
r = 0.0518;  b = 0.270;  kc = 6.283185307/1440;
Klx = 0.8;  Klv = 2.5;                   // position/velocity gains (used when pos_on = 1)
ang_max = 20;  udz = 0.03;  ub = 0.1;

// 1. IMU decoding -----------------------------------------------------------------
acc_fwd   = bt[0]*256  + bt[1];   if (acc_fwd   > 32767) acc_fwd   = acc_fwd   - 65536;   // AX
acc_up    = bt[4]*256  + bt[5];   if (acc_up    > 32767) acc_up    = acc_up    - 65536;   // AZ
gyro_raw  = bt[10]*256 + bt[11];  if (gyro_raw  > 32767) gyro_raw  = gyro_raw  - 65536;   // GY
gyroz_raw = bt[12]*256 + bt[13];  if (gyroz_raw > 32767) gyroz_raw = gyroz_raw - 65536;   // GZ
pitch_acc = 57.29578*atan2(sa*acc_fwd, sv*acc_up);

// 2. Gyro bias calibration, complementary filter and gyro heading ----------------
if (cal_count_prev < N_cal) {
    cal_count = cal_count_prev + 1;
    bias_sum  = bias_sum_prev  + gyro_raw;
    biasz_sum = biasz_sum_prev + gyroz_raw;
    pitch = pitch_acc;  pitch_rate = 0;  wz = 0;  yaw_gyro = 0;  ready = 0;
} else {
    cal_count = cal_count_prev;  bias_sum = bias_sum_prev;  biasz_sum = biasz_sum_prev;
    pitch_rate = sg*(gyro_raw - bias_sum/N_cal)/65.5;
    pitch = alpha*(pitch_prev + pitch_rate*Ts) + (1 - alpha)*pitch_acc;
    wz = sz*(gyroz_raw - biasz_sum/N_cal)/65.5;
    yaw_gyro = yaw_gyro_prev + wz*Ts;
    ready = 1;
}
pitch_err = pitch - th0;

// 3. Wheel odometry (internal frame) ------------------------------------------------
phiR = kc*NR;  phiL = kc*NL;
wR = kc*(NR - NR_prev)/Ts;  wL = kc*(NL - NL_prev)/Ts;
th = pitch_err/57.29578;
x = r*(0.5*(phiR + phiL) + th);
xd_raw = r*(0.5*(wR + wL) + pitch_rate/57.29578);
xd = xd_prev + alpha_x*(xd_raw - xd_prev);
yaw_enc = 57.29578*r*(phiR - phiL)/b;

// 4. Safety latch ---------------------------------------------------------------------
fallen = fallen_prev;
if (arm == 0) fallen = 0;
if (abs(pitch_err) > ang_max) fallen = 1;
if (ready != 0 && arm != 0 && fallen == 0) active = 1; else active = 0;

// 4b. Motion sequencer (identical to balance_lqr.c) --------------------------------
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
    if (routine_act == 1) {
        if (step == 1 || step == 3 || step == 5 || step == 7) ds_step = size_m;
        else dyaw_step = 90;
    } else if (routine_act == 2 || routine_act == 4) {
        ds_step = 6.283185307*size_m;
        dyaw_step = 360;
        if (step == 2) dyaw_step = -360;
    } else if (routine_act == 3) {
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
if (action == 3) {
    advanced_m = x_arm_prev - x_ref_prev;
    fraction = min(max((dx_seq - advanced_m)/(6.283185307*size_m), 0), 1);
    if (step == 1) yaw_seq = yaw_target - 360*fraction;
    else yaw_seq = yaw_target + 360*fraction;
    v_lim = min(v_max, size_m*w_max/57.29578);
}
busy = 0;
if (action != 0) busy = 1;

// 5. Trapezoidal position profile ----------------------------------------------------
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

// 6. Pitch loop: PD with fuzzy gain multipliers mp (proportional) and md (derivative)
ex = x - x_ref;
ev = xd - v_ref;
mp = 1;  md = 1;
en = min(max(pitch_err/8.0, -1.0), 1.0);      // normalised error   (8 deg  = 1)
gn = min(max(pitch_rate/60.0, -1.0), 1.0);    // normalised rate    (60 deg/s = 1)
ae = abs(en);
ag = abs(gn);

if (pitch_mode == 1) {
    // Sugeno fuzzy PD: piecewise-linear shapes on |en| and |gn| plus a phase term
    shape_p = 0.72 + 0.44*min(ae, 0.5) + 0.12*max(ae - 0.5, 0);
    shape_d = 0.85 + 0.30*min(ag, 0.5);
    phase = en*gn;
    mp = shape_p + 0.08*phase;
    md = shape_d - 0.12*phase;
}
if (pitch_mode == 2) {
    // Gain-scheduled fuzzy PD
    //   zone     : error membership, ramps from |e| = 1 deg to 3 deg
    //   w_dir    : robot falling away from upright (error and rate with same sign)
    //   risk     : predicted error e + 0.04*de, saturates at 8 deg
    //   rule_slow: slow fall (rate 0-12 deg/s)  -> more proportional gain
    //   rule_fast: fast fall (rate 4-12 deg/s)  -> more derivative gain
    e_pos = min(max(( pitch_err - 1.0)/2.0, 0.0), 1.0);
    e_neg = min(max((-pitch_err - 1.0)/2.0, 0.0), 1.0);
    g_pos = min(max( pitch_rate/10.0, 0.0), 1.0);
    g_neg = min(max(-pitch_rate/10.0, 0.0), 1.0);
    w_dir = e_pos*g_pos + e_neg*g_neg;
    away = max(sign(pitch_err)*pitch_rate, 0.0);
    zone = e_pos + e_neg;
    rule_slow = zone*min(away/4.0, 1.0)*max(1.0 - max(away - 4.0, 0.0)/8.0, 0.0);
    rule_fast = zone*min(max((away - 4.0)/8.0, 0.0), 1.0);
    risk = min(abs(pitch_err + 0.04*pitch_rate)/8.0, 1.0);
    mp = (0.65 + 0.45*risk)*(1.0 + 0.09*w_dir + 0.08*rule_slow);
    md = (1.0 + 0.20*ag*zone)*(1.0 + 0.20*w_dir + 0.12*rule_fast);
}
uP = Kp_pitch*mp*pitch_err;
uD = Kd_pitch*md*pitch_rate;
u_pitch = uP + uD;

uc_long = 0;
if (pos_on != 0) uc_long = Klx*ex + Klv*ev + Kff*v_ref + xi_prev;
uc = u_pitch + uc_long;

xi = xi_prev;
if (active == 0 || pos_on == 0) xi = 0;
else if (abs(uc) < 0.95)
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
    lim = min(0.3, 1 - abs(uc));
    ud = min(max(ud0, -lim), lim);
    if (abs(ep) >= db_y && ud == ud0 && abs(dpr) < 0.01)
        yaw_int = min(max(yaw_int_prev + Ts*Kiy*ed, -0.15), 0.15);
    else yaw_int = yaw_int_prev;
    ud = sH*ud;
} else {
    ud = 0;  yaw_int = 0;  yaw_ref = yaw_gyro;  yaw_arm = yaw_gyro;
}

// 8. Wheel mixer and dead-zone compensation ---------------------------------------
uR = uc + ud;  uL = uc - ud;
if (abs(uR) >= ub) dR = (udz + (1 - udz)*abs(uR))*sign(uR);
else dR = uR*(udz + (1 - udz)*ub)/ub;
if (abs(uL) >= ub) dL = (udz + (1 - udz)*abs(uL))*sign(uL);
else dL = uL*(udz + (1 - udz)*ub)/ub;

// 9. 2D odometry ------------------------------------------------------------------------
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
e_xy = 100*sqrt((Xo - Xr)*(Xo - Xr) + (Yo - Yr)*(Yo - Yr));
