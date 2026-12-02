function p = Motion_control_params()

%MOTION_PARAMS  
%   Values with the comment (MEASURE) need to be measured onf riday and then added

% --- Timing -------------------------------------------------------------
p.dt = 0.05;                 % control period [s] (20 Hz). Must match master loop.



% --- Geometry (MEASURE) -------------------------------------------------
p.wheel_radius = 0.028;      % measure wheel radius 
p.track_width  = 0.118;      % [distance betweeh the wheel contact points 
p.ticks_per_rev = 360;       % encoder ticks per wheel revolution which needs to be measured (optical rotary encoders(360 = 1 full rotation)



% --- Hardware mapping ---------------------------------------------------
p.ports     = {'B','C'};     % left and right motor ports
p.motor_dir = [1 1];         % flip a sign if a motor is mounted mirrored



% --- Limiting to a controlled speed (variable to change) -------------------------------------------------------------
p.v_max = 0.25;              % [m/s]   forward/back
p.w_max = 2.0;               % [rad/s] max yaw rate (biggest subject to change depdning on the actual results)
p.pwm_max = 100;             % [%]     
p.wheel_w_max = 12;          % [rad/s] max usable wheel speed




% --- Feedforward (MEASURE: run a PWM sweep, fit w = pwm/kV) --------------
p.motor_noload = 15;         % [rad/s] wheel speed a3
p.kV = 6.7   % [% per rad/s]





% --- PI wheel velocity controller (NEEDS TO BE TUNED) to ensure the speed doesnt slow or increase) --------------
p.Kp  = 3.0;                 % [% per rad/s]
p.Ki  = 10.0;                % [% per rad/s per s]


end
