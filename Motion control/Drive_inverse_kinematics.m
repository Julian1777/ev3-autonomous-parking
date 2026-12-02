function w_ref = Drive_inverse_kinematics(v, omega, p)
% Converts desired robot speed (v) and turning rate (omega) and applies to
% the right and left wheel 

% Calculate linear ground speed [m/s] for each wheel (turning left means right wheel goes faster)
vL = v - omega * p.track_width / 2;   % left wheel ground speed [m/s]
vR = v + omega * p.track_width / 2;   % right wheel ground speed [m/s]

% Convert ground speed [m/s] into wheel spinning speed [rad/s] using wheel radius
w_ref = [vL; vR] / p.wheel_radius;    
end
