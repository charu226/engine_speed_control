%% Step 9e: Try combinations of Kp and Ki and check them against REQ-01 to REQ-05
clear; clc;
engine_params; controller_params;
mdl = 'engine_closed_loop';
load_system(mdl);

KpList = [0.02 0.03 0.04 0.05 0.06];
KiList = [0.02 0.04 0.06 0.08 0.10];

fprintf('  Kp    Ki  | start peak settle |  dip  recov | removal peak recov | result\n')
for Kp_try = KpList
    for Ki_try = KiList
        A = run_case(mdl, Kp_try, Ki_try, 0, 500);   % scenario A: load added at 20 s
        B = run_case(mdl, Kp_try, Ki_try, 500, 0);   % scenario B: load removed at 20 s

        pass = abs(A.final - 1500) <= 15 && ...                    % REQ-01
               A.peakStart <= 1575 && A.settleStart <= 15 && ...  % REQ-02
               A.minAfter >= 1350 && A.recovery <= 5 && ...       % REQ-03
               B.maxAfter <= 1650 && B.recovery <= 5 && ...       % REQ-04
               A.uMin >= 0 && A.uMax <= 1;                        % REQ-05

        result = "fail";  if pass, result = "PASS"; end
        fprintf('%5.2f %5.2f |   %5.0f    %4.1f  | %5.0f  %4.2f |     %5.0f    %4.2f | %s\n', ...
            Kp_try, Ki_try, A.peakStart, A.settleStart, A.minAfter, A.recovery, ...
            B.maxAfter, B.recovery, result)
    end
end

%% --- Local function: run one scenario and measure the results ---
function m = run_case(mdl, Kp_try, Ki_try, loadBefore, loadAfter)
    in = Simulink.SimulationInput(mdl);
    in = in.setVariable('Kp', Kp_try);                 % overrides the value from the file
    in = in.setVariable('Ki', Ki_try);
    in = in.setBlockParameter([mdl '/load'], 'Before', num2str(loadBefore));
    in = in.setBlockParameter([mdl '/load'], 'After',  num2str(loadAfter));
    out = sim(in);

    r = out.logsout.get('rpm').Values;   u = out.logsout.get('u').Values;
    t = r.Time;   y = r.Data;
    tStep = 20;   band = 30;                           % recovery band: ±2 % of 1500 rpm
    before = t < tStep;   after = t >= tStep;

    m.final       = y(end);                            % speed at the end
    m.peakStart   = max(y(before));                    % highest speed during start-up
    m.settleStart = max([0; t(before & abs(y-1500) > band)]);       % last time outside band
    m.minAfter    = min(y(after));                     % lowest speed after the step
    m.maxAfter    = max(y(after));                     % highest speed after the step
    m.recovery    = max([tStep; t(after & abs(y-1500) > band)]) - tStep;
    m.uMin = min(u.Data);   m.uMax = max(u.Data);      % fuel range
end