%% Step 7: Open-loop analysis - does the engine meet the requirements WITHOUT control?
clear; clc; close all;
engine_params;
resultsDir = fullfile(currentProject().RootFolder, "results");
s  = tf('s');
G  = Tmax / ((tau*s + 1)*(J*s + b));      % fuel -> speed [rad/s]
u0 = b*w_ref/Tmax;                        % fuel for 1500 rpm at no load

%% 1) Start-up with fixed fuel (REQ-02)
info = stepinfo(u0*G*60/(2*pi), 'SettlingTimeThreshold', 0.02);
fprintf('Start-up: rise time %.1f s, settling time (2%%) %.1f s, overshoot %.1f %%\n', ...
        info.RiseTime, info.SettlingTime, info.Overshoot)

%% 2) How much load can it carry with fixed fuel? (REQ-01, REQ-03)
TL     = 0:5:100;                         % load torques to check [Nm]
w_ss   = (Tmax*u0 - TL) / b;              % steady-state speed from Equation 2
rpm_ss = max(0, w_ss) * 60/(2*pi);        % can't go below 0 (stall)

figure
plot(TL, rpm_ss, 'o-'), grid on
yline(1500*0.99, '--', 'REQ-01 lower limit', 'LabelVerticalAlignment', 'bottom')
xlabel('Load torque [Nm]'), ylabel('Steady-state speed [rpm]')
title('Open loop: speed vs. load with fixed fuel')
exportgraphics(gcf, fullfile(resultsDir, "open_loop_speed_vs_load.png"))
%% 3) Load removal: fuel set for 500 Nm, load drops to 0 at 60 s (REQ-04)
in = Simulink.SimulationInput('engine_open_loop');
in = in.setBlockParameter('engine_open_loop/fuel', 'Value', '(500 + b*w_ref)/Tmax');
in = in.setBlockParameter('engine_open_loop/load', 'Before', '500');
in = in.setBlockParameter('engine_open_loop/load', 'After', '0');
out  = sim(in);
rpmR = out.logsout.get('rpm').Values;

figure
plot(rpmR.Time, rpmR.Data), grid on
yline(1650, '--', 'REQ-04 limit')
xlabel('Time [s]'), ylabel('Speed [rpm]')
title('Open loop: 500 Nm load removed at 60 s')
fprintf('Max speed after load removal: %.0f rpm\n', max(rpmR.Data))
exportgraphics(gcf, fullfile(resultsDir, "open_loop_load_removal.png"))