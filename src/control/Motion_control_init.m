function mc = Motion_control_init(p, pose0)

if nargin < 2 || isempty(pose0)
    pose0 = [0; 0; 0];
end

mc.pose       = pose0(:);   % [three position [x; y; theta] and heading [m, m, rad]
mc.ticks_prev = [];         % previous encoder ticks [left and right]
mc.v_ref      = 0;          % speed reference [m/s]
mc.v          = 0;          % measured linear speed [m/s]
mc.omega      = 0;          % measured yaw rate [rad/s]
mc.w_meas     = [0; 0];     % current wheel speeds [left and right] [rad/s]
mc.I          = [0; 0];     % PI integral memory [left and right]
end