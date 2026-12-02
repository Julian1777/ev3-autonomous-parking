function [mc, pwm, state] = Motion_control_step(mc, cmd, ticks, p)

%three step process, sense convert and differential drive 


% 1) read encoders to update where the robot is (X:y:theta) and how fast
% its moving 
[mc, state] = Wheel_odemetry(mc, ticks, p);


% 2) Convert MPC command acceleration and yaw rate into v, omega
a = min(max(cmd(1), -p.a_max), p.a_max);
omega = min(max(cmd(2), -p.w_max), p.w_max);

mc.v_ref = mc.v_ref + a * p.dt;              % accceleration into speed 
mc.v_ref = min(max(mc.v_ref, -p.v_max), p.v_max);



% 3) Differential-drive inverse kinematics in order to calcaulte how much
% the left and right wheel need to move 
w_ref = Drive_inverse_kinematics(mc.v_ref, omega, p);



% 4) Wheel velocity PI + feedforward in order to calculate the motor power
% needed
[mc, pwm] = Wheel_velocity_controller(mc, w_ref, p);
end
