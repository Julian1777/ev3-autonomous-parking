function [mc, state] = Wheel_odemetry(mc, ticks, p, sample_dt)
% Uses wheel encoder ticks to track the robot's [x; y; theta] position and speed
if nargin < 4
    sample_dt = p.dt;
end

ticks = ticks(:);   % force ticks into a vertical [left; right] column vector

% first loop to just save ticks 
if isempty(mc.ticks_prev)
    mc.ticks_prev = ticks;
    state = [mc.pose(1); mc.pose(2); mc.v; mc.pose(3); mc.omega];
    return
end

% Finds out how many ticks the wheels turned since last loop 
dticks = (ticks - mc.ticks_prev) .* p.motor_dir(:);
mc.ticks_prev = ticks;   


% Convert tick change into radians, then into meters traveled by each wheel
dphi = dticks * (2*pi / p.ticks_per_rev);   % angle turned by each wheel [rad]
dL   = dphi(1) * p.wheel_radius;            % distance rolled by left wheel  [m]
dR   = dphi(2) * p.wheel_radius;            % distance rolled by right wheel  [m]



% Combine left and right wheel distances into robot center movement and turn angle
ds     = (dR + dL) / 2;              % forward distance traveled by center of robot [m]
dtheta = (dR - dL) / p.track_width;  % angle the robot turned [rad]



% Update the robot's [x; y; theta] position on the map using the midpoint angle of the turn
th_mid     = mc.pose(3) + dtheta / 2;                    % average heading during this step
mc.pose(1) = mc.pose(1) + ds * cos(th_mid);              % updates the x position 
mc.pose(2) = mc.pose(2) + ds * sin(th_mid);              % updates the y poistion 
mc.pose(3) = atan2(sin(mc.pose(3) + dtheta), cos(mc.pose(3) + dtheta));



% Calculate current wheel speeds [rad/s] and overall robot speed [m/s] & turn rate [rad/s]
mc.w_meas = dphi / sample_dt;
mc.v      = p.wheel_radius * (mc.w_meas(1) + mc.w_meas(2)) / 2;           
mc.omega  = p.wheel_radius * (mc.w_meas(2) - mc.w_meas(1)) / p.track_width; % turn rate of the robot



% Pack everything into the 5-element state vector expected by the MPC
state = [mc.pose(1:2); mc.v; mc.pose(3); mc.omega];
end
