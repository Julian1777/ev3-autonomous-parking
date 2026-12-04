function p = Motion_control_params()

%MOTION_PARAMS  
%   Values with the comment (MEASURE) need to be measured onf riday and then added

sys = load_system_params();

% --- Timing -------------------------------------------------------------
p.dt = sys.mpc.dt;           % control period [s] (10 Hz). Must match master loop.



% --- Geometry (MEASURE) -------------------------------------------------
p.wheel_radius = 0.028;      % measure wheel radius 
p.track_width  = sys.robot.track_width; % distance between the wheel contact points [m]
p.ticks_per_rev = 360;       % encoder ticks per wheel revolution which needs to be measured (optical rotary encoders(360 = 1 full rotation)



% --- Hardware mapping ---------------------------------------------------
p.ports     = {'B','C'};     % left and right motor ports
p.motor_dir = [1 1];         % flip a sign if a motor is mounted mirrored



% --- Limiting to a controlled speed (variable to change) -------------------------------------------------------------
p.v_max = sys.mpc.v_wheel_max; % [m/s]   forward/back, bounded by wheel speed
p.w_max = sys.mpc.omega_max; % [rad/s] max yaw rate
p.a_max = sys.mpc.a_wheel_max; % [m/s^2] max linear acceleration, bounded by wheel acceleration
p.pwm_max = 100;             % [%]     
p.wheel_w_max = 12;          % [rad/s] max usable wheel speed




% --- Feedforward (MEASURE: run a PWM sweep, fit w = pwm/kV) --------------
p.motor_noload = 15;         % [rad/s] wheel speed a3
p.kV = 6.7;  % [% per rad/s]





% --- PI wheel velocity controller (NEEDS TO BE TUNED) to ensure the speed doesnt slow or increase) --------------
p.Kp  = 3.0;                 % [% per rad/s]
p.Ki  = 10.0;                % [% per rad/s per s]


end
