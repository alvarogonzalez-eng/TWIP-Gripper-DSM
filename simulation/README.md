# Simulation

MATLAB scripts for the model and the controller design. No toolboxes are
required.

| File | Purpose |
|---|---|
| [`twip_params.m`](twip_params.m) | Physical parameters (CAD mass properties, motor datasheet and identification) and payload profiles |
| [`twip_dynamics.m`](twip_dynamics.m) | Nonlinear planar dynamics with a moving payload (Euler–Lagrange) |
| [`design_lqr.m`](design_lqr.m) | Robust discrete LQR: Bryson weights, grid search over 45 uncertain plants, nonlinear Monte Carlo check |
| [`fuzzy_gs_surface.m`](fuzzy_gs_surface.m) | Control surface of the gain-scheduled fuzzy PD (payload version) |

## Run

```matlab
cd simulation
design_lqr          % prints the gains and saves lqr_gains.mat
fuzzy_gs_surface    % writes media/figures/fuzzy_gs_surface.png
```

Expected output of `design_lqr`:

```
Unstable pole of the model: 4.89 1/s (measured: 4.90 +- 0.28)
Chosen maxima: x 0.4 m, th 8 deg, xd 1.0 m/s, thd 100 deg/s, duty 0.3
LQR: uc = 0.710*(x - x_ref) + 0.1579*eth + 3.987*(xd - v_ref) + 0.02816*gyr
Nonlinear Monte Carlo (+-25 %, delay 1-4, push + disturbance): 19/20 without falling
```

The model matches the robot: the unstable pole measured in free falls is
4.90 ± 0.28 1/s, against 4.89 1/s predicted.

`twip_params.m` describes the base version (3.1 kg from the CAD, without the
power bank). The payload profiles (`'low'`, `'high'`, `'lift'`) use an assumed
0.25 kg payload at 0.10 m and 0.30 m.
