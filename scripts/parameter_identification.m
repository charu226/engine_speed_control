%% Step 8: Parameter identification - estimate J and b from noisy measurements
clear; clc; close all;
engine_params;                        % true values: ONLY used to create the data
resultsDir = fullfile(currentProject().RootFolder, "results");
rng(1);                               % same random numbers every run -> repeatable

%% 1) Create "measured" data (in real life: a test on the engine)
Ts    = 0.1;                          % sensor sample time [s]
t     = (0:Ts:60)';                   % 60 s experiment
u     = 0.1 * ones(size(t));          % fuel step to 10 %
sigma = 10;                           % sensor noise [rpm]

w_true   = simulate_speed([J b], t, u, Tmax, tau);        % true speed [rad/s]
rpm_meas = w_true*60/(2*pi) + sigma*randn(size(t));       % add sensor noise

%% 2) Find the J and b that fit the data best
p0    = [2 1];                        % deliberately wrong first guess [J b]
cost  = @(p) sum((rpm_meas - simulate_speed(p, t, u, Tmax, tau)*60/(2*pi)).^2);
p_est = fminsearch(cost, p0);

fprintf('True:       J = %.3f   b = %.3f\n', J, b)
fprintf('Estimated:  J = %.3f   b = %.3f\n', p_est(1), p_est(2))
fprintf('Error:      J %.2f %%   b %.2f %%\n', 100*(p_est - [J b])./[J b])

%% 3) Plot: measured data vs fitted model
rpm_fit = simulate_speed(p_est, t, u, Tmax, tau)*60/(2*pi);
figure
plot(t, rpm_meas, '.', t, rpm_fit, 'LineWidth', 1.5), grid on
legend('Measured (noisy)', 'Fitted model', 'Location', 'southeast')
xlabel('Time [s]'), ylabel('Speed [rpm]')
title(sprintf('Identification: J = %.2f, b = %.3f', p_est))
exportgraphics(gcf, fullfile(resultsDir, "identification_fit.png"))

%% 4) Experiment: how does sensor noise affect the estimate?
for sigma_test = [0 10 50 200]
    rpm_n = w_true*60/(2*pi) + sigma_test*randn(size(t));
    c  = @(p) sum((rpm_n - simulate_speed(p, t, u, Tmax, tau)*60/(2*pi)).^2);
    pe = fminsearch(c, p0);
    fprintf('Noise %3d rpm:  J error %6.2f %%   b error %6.2f %%\n', ...
            sigma_test, 100*(pe - [J b])./[J b])
end

%% --- Local function: the model we fit ---
function w = simulate_speed(p, t, u, Tmax, tau)
    Jc = p(1);  bc = p(2);
    if Jc <= 0 || bc <= 0             % negative inertia or friction is impossible
        w = inf(size(t));  return
    end
    s = tf('s');
    G = Tmax / ((tau*s + 1)*(Jc*s + bc));
    w = lsim(G, u, t);
end