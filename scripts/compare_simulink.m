%% Step 6: Compare the Simulink model with the Euler script
sim_open_loop_euler;                          % Euler result: t, rpm and plot

out   = sim('engine_open_loop');              % run the Simulink model from a script
rpmSL = out.logsout.get('rpm').Values;        % logged signal: .Time and .Data

hold on
plot(rpmSL.Time, rpmSL.Data, '--', 'LineWidth', 1.5)
legend('Euler', 'Simulink')
hold off

rpmE = interp1(t, rpm, rpmSL.Time);           % Euler values at Simulink's time points
fprintf('Max difference Simulink vs Euler: %.2f rpm\n', max(abs(rpmE - rpmSL.Data)))
exportgraphics(gcf, fullfile(currentProject().RootFolder, "results", "simulink_vs_euler.png"))