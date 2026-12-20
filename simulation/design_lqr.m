%% DESIGN_LQR  Robust discrete LQR for the balance loop of TWIP-Gripper-DSM
% Discrete LQR (Ts = 10 ms) on the state [x th xd thd] with the PWM duty as input.
%
% Weights follow Bryson's rule, Q = diag(1/x_max^2), R = 1/u_max^2. Instead of
% fixing x_max by hand, a 3^5 = 243 grid of maximum values is evaluated and the
% gain with the smallest WORST-CASE spectral radius is kept. The worst case is
% taken over 45 plants that reproduce the real Formula Node loop:
%   - unfiltered gyro, wheel speed with an EMA (alpha_x = 0.2)
%   - 1 to 5 samples of input delay
%   - motor gain x0.6 to x1.8
%   - 30 random plants with +-25 % on mass, CoM, inertias and motor constants
% The chosen gain is then checked on the nonlinear model (twip_dynamics) with
% dead zone, Coulomb friction, sensor noise, pushes and random forces.
%
% Validation of the model on the robot: unstable pole 4.90 +- 0.28 1/s measured
% in free falls vs 4.84 1/s predicted.
%
% Output: lqr_gains.mat with K in Formula Node units
%   uc = K(1)*(x - x_ref) + K(2)*eth[deg] + K(3)*(xd - v_ref) + K(4)*gyr[deg/s]

clear; clc; close all; rng(5);
Ts = 0.01; ax = 0.2;                             % sample time and wheel-speed EMA
p = twip_params('none'); p.friction = false; p.u_dz = 0;
[A, B] = linearise(p);
fprintf('Unstable pole of the model: %.2f 1/s (measured: 4.90 +- 0.28)\n', max(real(eig(A))));
Me = expm([A B; zeros(1, 5)]*Ts); Ad = Me(1:4, 1:4); Bd = Me(1:4, 5);

%% Uncertainty set (45 plants)
unc = struct('A', {}, 'B', {}, 'd', {});
for d = 1:5, for kb = [0.6 1 1.8], unc(end + 1) = struct('A', A, 'B', kb*B, 'd', d); end, end 
fields = {'mb', 'lb', 'Jb', 'Jr', 'kt', 'ke'};
for k = 1:30
    q = p; for c = fields, q.(c{1}) = p.(c{1})*(1 + 0.25*(2*rand - 1)); end
    [Aq, Bq] = linearise(q);
    unc(end + 1) = struct('A', Aq, 'B', Bq*(0.7 + 0.8*rand), 'd', randi([1 5])); 
end

%% Grid of Bryson maximum values
xs = [0.1 0.2 0.4]; ths = [2 4 8]; vs = [0.2 0.5 1]; ws = [20 50 100]; us = [0.3 0.6 1];
best = struct('rho', inf);
for a = xs, for b = ths, for c = vs, for e = ws, for f = us
    Q = diag(1./[a, deg2rad(b), c, deg2rad(e)].^2); R = 1/f^2;
    K = dlqr_iter(Ad, Bd, Q, R);
    Kfn = -K.*[1 pi/180 1 pi/180];               % Formula Node units (deg, deg/s)
    rho = max(arrayfun(@(m) spectral_radius(m, Kfn, Ts, ax), unc));
    if rho < best.rho - 1e-4 || (abs(rho - best.rho) < 1e-4 && Kfn(4) < best.K(4))
        best = struct('rho', rho, 'K', Kfn, 'weights', [a b c e f]);
    end
end, end, end, end, end
K = best.K;
fprintf('\nChosen maxima: x %.1f m, th %d deg, xd %.1f m/s, thd %d deg/s, duty %.1f\n', best.weights);
fprintf('LQR: uc = %.3f*(x - x_ref) + %.4f*eth + %.3f*(xd - v_ref) + %.5f*gyr\n', K);
fprintf('Worst-case spectral radius: %.4f (%d plants)\n', best.rho, numel(unc));
fprintf('Delay robustness (nominal plant):');
for d = 0:8, fprintf(' %d:%.3f', d, spectral_radius(struct('A', A, 'B', B, 'd', d), K, Ts, ax)); end
fprintf('\nMotor gain robustness (delay 2):');
for kb = [0.3 0.5 0.7 1 1.5 2 3], fprintf(' x%.1f:%.3f', kb, spectral_radius(struct('A', A, 'B', kb*B, 'd', 2), K, Ts, ax)); end
fprintf('\n');
Kpd = [0 0.157 0 0.0013];                        % reference PD without state feedback
fprintf('Reference PD on the nominal plant (delay 2): radius %.4f\n', ...
    spectral_radius(struct('A', A, 'B', B, 'd', 2), Kpd, Ts, ax));


%% Nonlinear check: drift, push recovery and random disturbance
pn = twip_params('none'); pn.u_dz = 0.03*pn.Vbat; pn.friction = true; pn.tc = 0.02;
cfg = {Kpd, 'PD (no state feedback)'; K, 'LQR'};
fprintf('\n%-24s %10s %10s %10s %10s %10s\n', '', 'RMS pitch', 'RMS x', '|x| max', 'peak duty', 'push');
for c = 1:2
    R = sim_nl(pn, cfg{c, 1}, Ts, ax, 60, 0, 2, 1);
    S = sim_nl(pn, cfg{c, 1}, Ts, ax, 6, 0.6, 2, 0);
    if S.ok, push = sprintf('%.2f s', S.ts); else, push = 'falls'; end
    if R.ok
        fprintf('%-24s %6.2f deg %8.1f cm %8.1f cm %10.2f %10s\n', cfg{c, 2}, R.rms_p, ...
            100*rms(R.x), 100*max(abs(R.x)), max(abs(R.u)), push);
    else
        fprintf('%-24s falls or drifts away at %.1f s\n', cfg{c, 2}, R.tf);
    end
    res(c) = struct('R', R, 'S', S); %#ok<SAGROW>
end
n_ok = 0;
for k = 1:20
    q = pn; for cc = fields, q.(cc{1}) = pn.(cc{1})*(1 + 0.25*(2*rand - 1)); end
    S = sim_nl(q, K, Ts, ax, 10, 0.6, randi([1 4]), k + 10); n_ok = n_ok + S.ok;
end
fprintf('Nonlinear Monte Carlo (+-25 %%, delay 1-4, push + disturbance): %d/20 without falling\n', n_ok);

figure('Name', 'LQR vs PD');
for c = 1:2
    t = (0:numel(res(c).R.x) - 1)*Ts;
    subplot(3, 1, 1); plot(t, 100*res(c).R.x); hold on;
    subplot(3, 1, 2); plot(t, res(c).R.th); hold on;
    subplot(3, 1, 3); plot(t, res(c).R.u); hold on;
end
subplot(3, 1, 1); ylabel('x [cm]'); grid on; legend(cfg(:, 2)); title('Random disturbance, nonlinear model');
subplot(3, 1, 2); ylabel('\theta - \theta_0 [deg]'); grid on;
subplot(3, 1, 3); ylabel('duty'); xlabel('t [s]'); grid on;
save('lqr_gains.mat', 'K', 'best');

%% Local functions
function [A, B] = linearise(p)
% Central-difference linearisation around the upright equilibrium
n = 4; h = 1e-6; E = eye(n)*h; f = @(z, u) twip_dynamics(0, z, p.Vbat*u, p);
A = cell2mat(arrayfun(@(j) (f(E(:, j), 0) - f(-E(:, j), 0))/(2*h), 1:n, 'UniformOutput', false));
B = (f(zeros(n, 1), h) - f(zeros(n, 1), -h))/(2*h);
end

function K = dlqr_iter(A, B, Q, R)
% Discrete LQR by Riccati iteration (no toolbox required)
P = Q;
for k = 1:5000
    K = (R + B.'*P*B)\(B.'*P*A); Pn = Q + A.'*P*(A - B*K);
    if norm(Pn - P, 'fro') < 1e-10*norm(P, 'fro'), break; end
    P = Pn;
end
end

function r = spectral_radius(m, K, Ts, ax)
% Closed loop of the Formula Node: state [x th xd thd xdf u(k-1..k-d)],
% unfiltered gyro and wheel speed filtered with an EMA
Me = expm([m.A m.B; zeros(1, 5)]*Ts); Ad = Me(1:4, 1:4); Bd = Me(1:4, 5);
d = m.d; g = 180/pi; n = 5 + d;
Ku = [K(1), K(2)*g, 0, K(4)*g, K(3)];
Acl = zeros(n);
if d == 0
    Acl(1:5, 1:5) = [Ad + Bd*Ku(1:4), Bd*Ku(5); ax*[0 0 1 0], 1 - ax];
else
    Acl(1:4, 1:4) = Ad; Acl(1:4, n) = Bd;
    Acl(5, :) = [ax*[0 0 1 0], 1 - ax, zeros(1, d)];
    Acl(6, 1:5) = Ku;
    for k = 2:d, Acl(5 + k, 4 + k) = 1; end
end
r = max(abs(eig(Acl)));
end



function S = sim_nl(p, K, Ts, ax, T, push, d, seed)
% Nonlinear simulation with dead-zone compensation, input delay d, saturation,
% measurement noise and a random horizontal force (when seed > 0)
if seed > 0, rng(seed); end
N = round(T/Ts); ns = 10; h = Ts/ns; g = 180/pi; udz = p.u_dz/p.Vbat;
z = [0; 0; 0; push]; xdf = 0; buf = zeros(d, 1);
S.x = zeros(N, 1); S.th = S.x; S.u = S.x; S.ok = true; S.tf = T; S.ts = 0;
for k = 1:N
    th = g*z(2) + 0.05*randn*(seed > 0); gy = g*z(4) + 0.5*randn*(seed > 0);
    xdf = xdf + ax*(z(3) - xdf);
    uc = min(max(K(1)*z(1) + K(2)*th + K(3)*xdf + K(4)*gy, -1), 1);
    if abs(uc) > 1e-4, du = sign(uc)*(udz + (1 - udz)*abs(uc)); else, du = 0; end
    up = buf(end); buf = [du; buf(1:end-1)];
    F = 2*randn*(seed > 0); p.Fext = @(t) F;
    for j = 1:ns, z = z + h*twip_dynamics(0, z, p.Vbat*up, p); end
    S.x(k) = z(1); S.th(k) = g*z(2); S.u(k) = uc;
    if abs(g*z(2)) > 25 || abs(z(1)) > 2
        S.ok = false; S.tf = k*Ts; S.x = S.x(1:k); S.th = S.th(1:k); S.u = S.u(1:k); break;
    end
end
S.rms_p = rms(S.th);
f = find(abs(S.th) > 1, 1, 'last'); if ~isempty(f), S.ts = f*Ts; end
end
