%% Step 11: Robustness - do the requirements hold when the engine differs by ±20 %?
clear; clc; close all;
engine_params; controller_params; sensor_params;
mdl = 'engine_closed_loop';  load_system(mdl);
resultsDir = fullfile(currentProject().RootFolder, "results");
nominal = struct('J', J, 'b', b, 'tau', tau, 'Tmax', Tmax);
pn = fieldnames(nominal);

%% Build the list of test cases
cases = {nominal};  labels = "nominal";
for k = 1:numel(pn)                              % 1) one parameter at a time
    for f = [0.8 1.2]
        c = nominal;  c.(pn{k}) = nominal.(pn{k}) * f;
        cases{end+1} = c;
        labels(end+1) = sprintf('%s %+d%%', pn{k}, round(100*(f-1)));
    end
end
for i = 0:15                                     % 2) all 16 corners (order: J b tau Tmax)
    c = nominal;  code = "";
    for k = 1:numel(pn)
        if bitget(i, k), f = 1.2; code = code + "+"; else, f = 0.8; code = code + "-"; end
        c.(pn{k}) = nominal.(pn{k}) * f;
    end
    cases{end+1} = c;  labels(end+1) = "corner " + code;
end

%% Run all cases and check REQ-01 to REQ-05
n = numel(cases);
Case = labels';  StartPeak = zeros(n,1);  Dip = zeros(n,1);  RemovalPeak = zeros(n,1);
Failed = strings(n,1);  Result = strings(n,1);
for i = 1:n
    A = run_case(mdl, 0, 500, cases{i});         % load added at 20 s
    B = run_case(mdl, 500, 0, cases{i});         % load removed at 20 s
    f = strings(0);
    if abs(A.final - 1500) > 15,                    f(end+1) = "REQ-01"; end
    if A.peakStart > 1575 || A.settleStart > 15,    f(end+1) = "REQ-02"; end
    if A.minAfter < 1350 || A.recovery > 5,         f(end+1) = "REQ-03"; end
    if B.maxAfter > 1650 || B.recovery > 5,         f(end+1) = "REQ-04"; end
    if A.uMin < 0 || A.uMax > 1,                    f(end+1) = "REQ-05"; end
    StartPeak(i) = round(A.peakStart);  Dip(i) = round(A.minAfter);
    RemovalPeak(i) = round(B.maxAfter); Failed(i) = strjoin(f, ", ");
    if isempty(f), Result(i) = "PASS"; else, Result(i) = "fail"; end
end

R = table(Case, StartPeak, Dip, RemovalPeak, Failed, Result);
disp(R)
fprintf('%d of %d cases pass all requirements.\n', sum(Result == "PASS"), n)
writetable(R, fullfile(resultsDir, "robustness_results.csv"))

%% --- Local function: run one case and measure ---
function m = run_case(mdl, loadBefore, loadAfter, vars)
    in = Simulink.SimulationInput(mdl);
    in = in.setBlockParameter([mdl '/load'], 'Before', num2str(loadBefore));
    in = in.setBlockParameter([mdl '/load'], 'After',  num2str(loadAfter));
    names = fieldnames(vars);
    for k = 1:numel(names), in = in.setVariable(names{k}, vars.(names{k})); end
    out = sim(in);

    r = out.logsout.get('rpm').Values;   u = out.logsout.get('u').Values;
    t = r.Time;   y = r.Data;   tStep = 20;   band = 30;
    before = t < tStep;   after = t >= tStep;
    m.final       = y(end);
    m.peakStart   = max(y(before));
    m.settleStart = max([0; t(before & abs(y-1500) > band)]);
    m.minAfter    = min(y(after));
    m.maxAfter    = max(y(after));
    m.recovery    = max([tStep; t(after & abs(y-1500) > band)]) - tStep;
    m.uMin = min(u.Data);   m.uMax = max(u.Data);
end