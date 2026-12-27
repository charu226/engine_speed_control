%% Step 4: Transfer functions of the engine
sim_open_loop_euler;                  % Euler result (t, rpm, u, Tload) and its plot

s  = tf('s');                         % the Laplace variable s
G  = Tmax / ((tau*s + 1)*(J*s + b));  % fuel        -> speed [rad/s]
Gd = -1 / (J*s + b);                  % load torque -> speed [rad/s]

G, Gd                                 % show both in the Command Window
fprintf('DC gain fuel -> speed: %.0f rad/s per unit fuel\n', dcgain(G))
fprintf('DC gain load -> speed: %.1f rad/s per Nm\n', dcgain(Gd))
disp('Poles of G:'), disp(pole(G))

% --- Simulate with BOTH inputs, exactly as in the Euler script ---
sys   = [G, Gd];                      % one system with two inputs
wTF   = lsim(sys, [u; Tload]', t);    % inputs as columns: [fuel, load]
rpmTF = wTF * 60/(2*pi);

hold on
plot(t, rpmTF, '--', 'LineWidth', 1.5)
legend('Euler', 'Transfer function')
hold off

mask = t < 64;                        % compare only before the stall
fprintf('Max difference before stall: %.2f rpm\n', ...
        max(abs(rpm(mask)' - rpmTF(mask))))