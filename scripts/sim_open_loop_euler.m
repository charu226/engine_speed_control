%% Open-loop engine simulation with the Euler method
clear; clc;
engine_params;                      % load Tmax, tau, J, b, w_ref

% --- Check of my hand calculation (steady state) ---
u_noload = b*w_ref / Tmax;
u_load   = (500 + b*w_ref) / Tmax;
fprintf('Fuel for 1500 rpm, no load:  %.4f\n', u_noload)
fprintf('Fuel for 1500 rpm, 500 Nm:   %.4f\n', u_load)

% --- Simulation settings ---
dt   = 0.001;                       % time step [s]
tEnd = 80;                          % simulation time [s]
t    = 0:dt:tEnd;
N    = numel(t);                    % number of time points

% --- Inputs ---
u     = u_noload * ones(1, N);      % fixed fuel, never changes
Tload = zeros(1, N);
Tload(t >= 60) = 200;               % 200 Nm load from 60 s on

% --- States (engine starts standing still) ---
Te = zeros(1, N);                   % engine torque [Nm]
w  = zeros(1, N);                   % speed [rad/s]

% --- Euler loop: step forward in time ---
for k = 1:N-1
    dTe = (Tmax*u(k) - Te(k)) / tau;            % Equation 1
    dw  = (Te(k) - Tload(k) - b*w(k)) / J;      % Equation 2
    Te(k+1) = Te(k) + dTe*dt;
    w(k+1)  = max(0, w(k) + dw*dt);             % speed can't go below 0
end

% --- Plot ---
rpm = w * 60/(2*pi);
plot(t, rpm), grid on
xlabel('Time [s]'), ylabel('Speed [rpm]')
title('Open loop: fixed fuel, 200 Nm load at 60 s')