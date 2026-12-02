function [mc, pwm] = Wheel_velocity_controller(mc, w_ref, p)

w_ref = w_ref(:);     % force target wheel speeds into a vertical [left; right] column
pwm   = zeros(2,1);   % create an empty [0; 0] list to store our final motor commands


for i = 1:2
    %  Finds the speed error
    e = w_ref(i) - mc.w_meas(i);
    %  Feedforward
    ff = p.kV * w_ref(i);
    mc.I(i) = mc.I(i) + p.Ki * e * p.dt;
    mc.I(i) = min(max(mc.I(i), -p.pwm_max), p.pwm_max);
    u     = ff + p.Kp * e + mc.I(i);
    u_sat = min(max(u, -p.pwm_max), p.pwm_max);

    %  If the robot is stopped and asked to stay stopped
    if abs(w_ref(i)) <= 0.05 && abs(mc.w_meas(i)) < 0.05
        mc.I(i) = 0;
        u_sat   = 0;
    end

    % Save the final clamped motor power (%) for this wheel
    pwm(i) = u_sat;
end
end
