Kp = 0.12;        % proportional gain (robust retune with soft start)
Ki = 0.10;        % integral gain
Ts_ctrl = 0.02;   % controller sample time [s]
T_ramp  = 3;      % soft start: target speed ramps up over 3 s