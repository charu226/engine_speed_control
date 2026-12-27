%% Step 10: Disturbance testing - situations the controller was NOT tuned for
clear; clc; close all;
engine_params; controller_params; sensor_params;
mdl = 'engine_closed_loop';  load_system(mdl);
resultsDir = fullfile(currentProject().RootFolder, "results");

%% 1) Load steps of different sizes (added at 20 s)
figure; hold on; grid on
fprintf('--- Load added ---\n')
for L = [100 250 500 750 950]
    out = run_sim(mdl, 0, L, struct());
    r = out.logsout.get('rpm').Values;   after = r.Time >= 20;
    plot(r.Time, r.Data, 'DisplayName', sprintf('%d Nm', L))
    fprintf('Load %4d Nm: dip to %5.0f rpm, final %5.0f rpm\n', ...
            L, min(r.Data(after)), r.Data(end))
end
yline(1350, '--', 'REQ-03 limit', 'HandleVisibility', 'off')
xlabel('Time [s]'), ylabel('Speed [rpm]'), legend('Location', 'southwest')
title('Disturbance test: load steps of different sizes')
exportgraphics(gcf, fullfile(resultsDir, "disturbance_load_sizes.png"))

%% 2) Load removal of different sizes (removed at 20 s)
fprintf('--- Load removed ---\n')
for L = [100 250 500 750]
    out = run_sim(mdl, L, 0, struct());
    r = out.logsout.get('rpm').Values;   after = r.Time >= 20;
    fprintf('Load %4d Nm removed: peak %5.0f rpm\n', L, max(r.Data(after)))
end

%% 3) Noisy speed sensor
fprintf('--- Sensor noise ---\n')
figure; hold on; grid on
for sd = [0 1 5]                              % noise std [rad/s] (1 rad/s ~ 10 rpm)
    out = run_sim(mdl, 0, 500, struct('noise_std', sd));
    r = out.logsout.get('rpm').Values;   u = out.logsout.get('u').Values;
    calm  = r.Time > 10 & r.Time < 20;        % steady part before the load
    calmU = u.Time > 10 & u.Time < 20;
    fprintf('Noise %d rad/s: speed ripple (std) %5.2f rpm, fuel ripple (std) %6.4f\n', ...
            sd, std(r.Data(calm)), std(u.Data(calmU)))
    stairs(u.Time, u.Data, 'DisplayName', sprintf('noise %d rad/s', sd))
end
xlabel('Time [s]'), ylabel('Fuel command [-]'), legend
title('Disturbance test: effect of sensor noise on the fuel command')
exportgraphics(gcf, fullfile(resultsDir, "disturbance_sensor_noise.png"))

%% 4) Sensor failure: sensor reads 0 from t = 30 s (load 500 Nm from 20 s)
out = run_sim(mdl, 0, 500, struct('t_fail', 30));
r = out.logsout.get('rpm').Values;
figure; plot(r.Time, r.Data), grid on
xline(30, '--', 'sensor fails')
xlabel('Time [s]'), ylabel('True speed [rpm]')
title('Disturbance test: speed sensor fails at 30 s')
exportgraphics(gcf, fullfile(resultsDir, "disturbance_sensor_failure.png"))
fprintf('--- Sensor failure ---\nTrue speed reaches %5.0f rpm\n', max(r.Data))

%% --- Local function: run the model with a load step and optional variables ---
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