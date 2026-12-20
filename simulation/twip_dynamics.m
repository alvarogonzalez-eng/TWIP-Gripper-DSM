function [dx, info] = twip_dynamics(t, x, u, p)
%TWIP_DYNAMICS Nonlinear planar dynamics of the TWIP with a moving payload.
%   [dx, info] = twip_dynamics(t, x, u, p)
%
%   x = [x; th; xd; thd]   axle position, pitch angle and their rates
%   u                      voltage per motor ('voltage') or total torque ('torque')
%
%   M(q,h)*qdd + C(q,qd)*qd + g(q,h) + d(q,qd,h,hd,hdd) = B*tau + Qext
%
%   info (optional) returns M, C, g, d, B, tau, energy, generalised momentum
%   in x and the elevator force Fh, useful to validate the model.

th = x(2); xd = x(3); thd = x(4);
qd = [xd; thd];
[h, hd, hdd, mp] = p.load(t, p);

s = sin(th); c = cos(th);
S  = p.mb*p.lb + mp*h;                       % mass-length product
J  = p.Jb + mp*h^2;                          % pitch inertia about the axle
Mx = p.mb + mp + 2*p.mw + 2*p.Iw/p.r^2;
a  = 2*p.Jr/p.r;

M = [Mx + a/p.r,  S*c - a;
     S*c - a,     J + 2*p.Jr];
C = [0, -S*s*thd;
     0,  0];
g = [0; -S*p.g*s];
d = mp*[hdd*s + 2*hd*c*thd;                  % terms due to the moving payload
        2*h*hd*thd];
B = [1/p.r; -1];

w_rel = xd/p.r - thd;                        % wheel speed relative to the body
switch p.input_mode
    case 'voltage', tau = 2*p.motor(u, w_rel, p);
    case 'torque',  tau = u;
    otherwise, error('twip_dynamics:mode', 'Unknown input_mode');
end
tau  = tau - 2*p.friction_fn(w_rel, p);
Qext = p.Fext(t)*[1; p.lF*c];

qdd = M \ (B*tau + Qext - C*qd - g - d);
dx  = [qd; qdd];

if nargout > 1
    T  = 0.5*(qd.'*M*qd) + mp*(0.5*hd^2 + xd*hd*s);
    V  = S*p.g*c;
    info = struct('M', M, 'C', C, 'g', g, 'd', d, 'B', B, 'tau', tau, ...
        'w_rel', w_rel, 'h', h, 'hd', hd, 'hdd', hdd, 'mp', mp, 'S', S, 'J', J, ...
        'T', T, 'V', V, 'E', T + V, ...
        'px', M(1,:)*qd + mp*hd*s, ...
        'Fh', mp*(hdd + qdd(1)*s - h*thd^2 + p.g*c), ...
        'qdd', qdd);
end
end
