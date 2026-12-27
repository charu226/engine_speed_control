% controller_params.m - controller settings
Kp = 0.04;      % proportional gain [fuel per rad/s of error]
Ki = 0.06;      % integral gain [fuel per rad of accumulated error]
Ts_ctrl = 0.02;   % controller sample time [s] (runs every 20 ms)