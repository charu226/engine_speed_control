%% Step 10b: Test the safety function (REQ-06)
clear; clc; close all;
engine_params; controller_params; sensor_params;
mdl = 'engine_closed_loop';  load_system(mdl);
resultsDir = fullfile(currentProject().RootFolder, "results");

%% 1) Sensor fails at 30 s -> fuel must be 0 within 0.2 s
out = run_sim(mdl, 0, 500, struct('t_fail', 30));
r = out.logsout.get('rpm').Values;   u = out.logsout.get('u').Values;
f = out.logsout.get('fault').Values;

tCut = u.Time(find(u.Time >= 30 & u.Data == 0, 1));
fprintf('Sensor fails at 30 s: fuel cut at %.2f s (%.0f ms later), max speed %.0f rpm\n', ...
        tCut, 1000*(tCut - 30), max(r.Data))

figure
subplot(3,1,1), plot(r.Time, r.Data), grid on, ylabel('Speed [rpm]')
title('Safety test: speed sensor fails at 30 s')
subplot(3,1,2), stairs(u.Time, u.Data), grid on, ylabel('Fuel [-]')
subplot(3,1,3), stairs(f.Time, f.Data), grid on, ylabel('Fault'), xlabel('Time [s]')
exportgraphics(gcf, fullfile(resultsDir, "safety_sensor_failure.png"))

%% 2) No false alarms in normal and difficult conditions
fprintf('--- False alarm check (fault must stay 0) ---\n')
names = ["500 Nm load", "950 Nm overload", "500 Nm + noise 5 rad/s"];
loads = [500 950 500];
vars  = {struct(), struct(), struct('noise_std', 5)};
for k = 1:3
    out = run_sim(mdl, 0, loads(k), vars{k});
    f = out.logsout.get('fault').Values;
    fprintf('%-25s max fault = %d\n', names(k), max(f.Data))
end

%% --- Local function (same as in disturbance_tests.m) ---
function out = run_sim(mdl, loadBefore, loadAfter, vars)
    in = Simulink.SimulationInput(mdl);
    in = in.setBlockParameter([mdl '/load'], 'Before', num2str(loadBefore));
    in = in.setBlockParameter([mdl '/load'], 'After',  num2str(loadAfter));
    names = fieldnames(vars);
    for k = 1:numel(names)
        in = in.setVariable(names{k}, vars.(names{k}));
    end
    out = sim(in);
end