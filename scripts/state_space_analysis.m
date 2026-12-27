%% Step 5: State-space model of the engine
transfer_function_analysis;           % runs Steps 3 and 4: t, u, Tload, rpm, rpmTF and plot

A = [-1/tau   0
      1/J    -b/J];
B = [Tmax/tau   0
     0         -1/J];
C = [0 1];                            % we measure the speed
D = [0 0];

ssys = ss(A, B, C, D);
ssys.InputName  = {'fuel', 'load'};
ssys.OutputName = {'speed'};
ssys.StateName  = {'Te', 'w'};

disp('Eigenvalues of A:'), disp(eig(A))

wSS   = lsim(ssys, [u; Tload]', t);
rpmSS = wSS * 60/(2*pi);

hold on
plot(t, rpmSS, ':', 'LineWidth', 2)
legend('Euler', 'Transfer function', 'State-space')
hold off

fprintf('Max difference state-space vs TF: %.2e rpm\n', max(abs(rpmSS - rpmTF)))

% Convert back to transfer functions
Gback = minreal(tf(ssys))

exportgraphics(gcf, fullfile(currentProject().RootFolder, "results", "open_loop_model_comparison.png"))