%% FUZZY_GS_SURFACE  Control surface of the gain-scheduled fuzzy PD
% Plots the balance duty produced by the payload-version controller
% (firmware/myrio/formula-nodes/balance_fuzzy_gs.c, pitch_mode = 2) over the
% pitch error / pitch rate plane, and saves it to media/figures/fuzzy_gs_surface.png.
%
%   u = mp(e,de)*Kp*e + md(e,de)*Kd*de,   Kp = 0.275 duty/deg, Kd = 0.006 duty/(deg/s)

clear; clc;
Kp = 0.275; Kd = 0.006;
[E, G] = meshgrid(-8:0.125:8, -60:1:60);
[mp, md] = schedule(E, G);
U = 100*min(1, max(-1, Kp*mp.*E + Kd*md.*G));     % duty in percent

f = figure('Color', 'white', 'Position', [50 50 800 540]);
ax = axes(f, 'Position', [.12 .19 .80 .74]);
surf(ax, E, G, U, 'EdgeColor', 'none', 'FaceColor', 'interp'); hold(ax, 'on');
mesh(ax, E(1:10:end, 1:8:end), G(1:10:end, 1:8:end), U(1:10:end, 1:8:end), ...
    'FaceColor', 'none', 'EdgeColor', [.32 .40 .45], 'LineWidth', .38);
cols = [.07 .25 .51; .23 .55 .74; .89 .94 .93; .96 .63 .34; .65 .18 .10];
colormap(ax, interp1(linspace(0, 1, 5), cols, linspace(0, 1, 256)));
view(ax, -42, 25); grid(ax, 'on'); box(ax, 'on'); axis(ax, 'tight'); zlim(ax, [-100 100]);
xticks(ax, -8:4:8); yticks(ax, -60:30:60); zticks(ax, -100:50:100);
xlabel(ax, 'Pitch error (deg)'); ylabel(ax, 'Pitch rate (deg/s)'); zlabel(ax, 'Balance duty (%)');
set(ax, 'FontName', 'Arial', 'FontSize', 13, 'GridAlpha', .18, 'Projection', 'orthographic');

out = fullfile(fileparts(mfilename('fullpath')), '..', 'media', 'figures', 'fuzzy_gs_surface.png');
exportgraphics(f, out, 'Resolution', 300, 'BackgroundColor', 'white');

function [mp, md] = schedule(e, g)
% Gain multipliers of the scheduled PD (same rules as the Formula Node)
sat  = @(a) max(0, min(1, a));
zone = sat((abs(e) - 1)/2);                       % |e| between 1 and 3 deg
away = max(sign(e).*g, 0);                        % rate away from upright
w    = zone.*sat(away/10);                        % falling-away membership
rho  = sat(abs(e + .04*g)/8);                     % risk: predicted error
slow = zone.*sat(away/4).*sat(1 - max(away - 4, 0)/8);
fast = zone.*sat((away - 4)/8);
mp = (.65 + .45*rho).*(1 + .09*w + .08*slow);
md = (1 + .2*sat(abs(g)/60).*zone).*(1 + .2*w + .12*fast);
end
