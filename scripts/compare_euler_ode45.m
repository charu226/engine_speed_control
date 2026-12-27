%% Compare the Euler method with ode45
sim_open_loop_euler;                  % run my Euler script first: gives t, rpm and the plot

u0 = b*w_ref/Tmax;                    % same fixed fuel as before
f  = @(tt, x) engine_rhs(tt, x, u0, Tmax, tau, J, b);

opts = odeset('Events', @stall_event, 'MaxStep', 0.05);
[tO, xO] = ode45(f, [0 80], [0; 0], opts);   % start: Te = 0, w = 0
rpmO = xO(:,2) * 60/(2*pi);

hold on
plot(tO, rpmO, '--', 'LineWidth', 1.5)
legend('Euler (dt = 1 ms)', 'ode45')
hold off

% --- Compare the two methods ---
rpmE = interp1(t, rpm, tO);           % Euler values at the ode45 time points
fprintf('Max difference Euler vs ode45: %.2f rpm\n', max(abs(rpmE - rpmO)))
fprintf('ode45 stall time: %.2f s\n', tO(end))
[maxDiff, i] = max(abs(rpmE - rpmO));
fprintf('Largest difference at t = %.2f s\n', tO(i))
%% --- Local functions ---
function dx = engine_rhs(t, x, u, Tmax, tau, J, b)
    Te = x(1);  w = x(2);                % state vector x = [Te; w]
    Tload = 200 * (t >= 60);             % load step at 60 s
    dTe = (Tmax*u - Te) / tau;           % Equation 1
    dw  = (Te - Tload - b*w) / J;        % Equation 2
    dx  = [dTe; dw];
end

function [value, isterminal, direction] = stall_event(~, x)
    value      = x(2);   % watch the speed
    isterminal = 1;      % stop the simulation...
    direction  = -1;     % ...when the speed falls through 0
end
