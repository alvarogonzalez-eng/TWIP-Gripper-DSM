function p = twip_params(payload)
%TWIP_PARAMS Physical parameters of the planar TWIP model (SI units).
%   p = twip_params(payload)
%
%   payload = 'none'  no payload, elevator down (default)
%             'low'   payload on the elevator, low position
%             'high'  payload on the elevator, high position
%             'lift'  payload raised and lowered during the run
%
%   Mass properties come from the Inventor assembly; motor constants from the
%   TorqueNADO datasheet and a first-order-plus-dead-time identification.
%   Model functions are stored as handles that receive p, so a field may be
%   changed after p is created.

if nargin < 1, payload = 'none'; end
p.payload = payload;
p.g = 9.81;

%% Complete robot (wheels included), Inventor axes: X lateral, Y up, Z forward
p.m_tot   = 3.087;              % kg
p.dz_cm   = 0.16735;            % m, CoM height above the wheel axle
p.dx_cm   = 0.0108;             % m, CoM forward offset from the axle
p.Icg_pit = 68259.756e-6;       % kg m^2, pitch inertia about the CoM
p.Icg_yaw = 19064.104e-6;       % kg m^2, yaw inertia about the CoM
p.l_tot   = hypot(p.dz_cm, p.dx_cm);
p.th0     = atan2(p.dx_cm, p.dz_cm);   % rad, equilibrium tilt (CoM above the axle)

%% Wheels (per wheel)
p.r  = 0.0518;                  % m, measured
p.b  = 0.270;                   % m, track width
p.mw = 0.132;                   % kg, TETRIX 4 in wheel
p.Iw = 0.5*p.mw*p.r^2;          % kg m^2, uniform disc

%% Body without wheels (the wheel CoM lies on the axle)
p.mb   = p.m_tot - 2*p.mw;
p.lb   = p.m_tot*p.l_tot/p.mb;
p.Jb   = p.Icg_pit + p.m_tot*p.l_tot^2 - 2*p.Iw;   % kg m^2, about the axle
p.Jpsi = p.Icg_yaw + p.m_tot*p.dx_cm^2;           % kg m^2, yaw about the axle centre

%% TorqueNADO 60:1 gearmotor, referred to the output shaft
p.Vnom   = 12;                  % V
p.w_free = 100*2*pi/60;         % rad/s, no-load speed (datasheet)
p.tau_st = 4.9;                 % N m, stall torque (datasheet)
p.I_st   = 11.5;                % A, stall current (datasheet)
p.K_id   = 8.62;                % (rad/s)/duty, identified gain
p.Tp_id  = 0.0875;              % s, identified time constant
p.Td_id  = 0.0281;              % s, identified dead time
p.Vbat   = 12.0;                % V
p.Ra = p.Vnom/p.I_st;
p.kt = p.tau_st/p.I_st;
p.ke = p.Vnom/p.w_free;
p.Jr = p.kt/p.Ra*p.ke*p.Tp_id - p.Iw;   % reflected rotor inertia (n^2 Jm)
p.bv = 1e-3;                    % N m s/rad, viscous friction (assumed)
p.tc = 0.05;                    % N m, Coulomb friction (assumed)
p.w_eps = 0.05;                 % rad/s, smoothing of sign() in Coulomb friction
p.u_dz  = 0.085*p.Vbat;         % V, motor dead zone (0.085 duty, measured on the bench)
p.cpr   = 1440;                 % encoder counts per output revolution

%% Payload and elevator
p.mp_nom = 0.25;                % kg, nominal payload (assumed)
p.h_low  = 0.10;                % m above the axle (assumed)
p.h_high = 0.30;                % m above the axle (assumed)
p.t_up   = 3.0;                 % s, start of the lift ('lift' profile)
p.t_down = 8.0;                 % s, start of the descent
p.T_move = 2.0;                 % s, duration of each movement

%% Simulation options
p.input_mode = 'voltage';       % 'voltage' (per motor) | 'torque' (total)
p.friction = true;
p.Fext = @(t) 0;                % N, external horizontal force on the body
p.lF   = 0.25;                  % m, height where Fext is applied

%% Model handles
p.load        = @(t, p) payload_profile(t, p);
p.motor       = @(u, w, p) motor_model(u, w, p);
p.friction_fn = @(w, p) p.friction*(p.bv*w + p.tc*tanh(w/p.w_eps));
end

function [h, hd, hdd, mp] = payload_profile(t, p)
switch p.payload
    case 'none'
        mp = 0;        h = p.h_low*ones(size(t));  hd = zeros(size(t)); hdd = hd;
    case 'low'
        mp = p.mp_nom; h = p.h_low*ones(size(t));  hd = zeros(size(t)); hdd = hd;
    case 'high'
        mp = p.mp_nom; h = p.h_high*ones(size(t)); hd = zeros(size(t)); hdd = hd;
    case 'lift'
        mp = p.mp_nom;
        dh = p.h_high - p.h_low;
        [s1, v1, a1] = quintic(t, p.t_up, p.T_move);
        [s2, v2, a2] = quintic(t, p.t_down, p.T_move);
        h   = p.h_low + dh*(s1 - s2);
        hd  = dh*(v1 - v2);
        hdd = dh*(a1 - a2);
    otherwise
        error('twip_params:payload', 'Unknown payload profile: %s', p.payload);
end
end

function [s, sd, sdd] = quintic(t, t0, T)
% Smooth 0 -> 1 transition (zero velocity and acceleration at both ends)
tau = min(max((t - t0)/T, 0), 1);
s   = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;
sd  = (30*tau.^2 - 60*tau.^3 + 30*tau.^4)/T;
sdd = (60*tau - 180*tau.^2 + 120*tau.^3)/T^2;
end

function tau = motor_model(u, w, p)
% DC motor torque with supply saturation and dead zone
u_sat = min(max(u, -p.Vbat), p.Vbat);
u_eff = sign(u_sat).*max(abs(u_sat) - p.u_dz, 0);
tau   = p.kt/p.Ra*(u_eff - p.ke*w);
end
