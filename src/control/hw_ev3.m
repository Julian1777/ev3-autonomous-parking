classdef hw_ev3 < handle
% Connects MATLAB to the physical LEGO EV3 brick to read encoders and spin the motors

    % Private variables stored inside this object so all methods below can access them
    properties (Access = private)
        brick   % connection object to the EV3 brick
        mL      % left motor object
        mR      % right motor object
        p       % parameter struct (from Motion_control_params)
    end

    methods
        % Constructor: runs automatically when you call hw = hw_ev3(p, ...)
        function obj = hw_ev3(p, connection)
            obj.p = p;                                        
            if nargin < 2, connection = 'usb'; end            % default to USB if no connection type is given
            obj.brick = legoev3(connection);                  % connect to the EV3 brick (e.g., 'usb' or IP address)
            obj.mL    = motor(obj.brick, p.ports{1});         % link left motor to port (might change depending on the ev3)
            obj.mR    = motor(obj.brick, p.ports{2});         % link right motor to pprt
            resetRotation(obj.mL);                            
            resetRotation(obj.mR);                            
        end

        % Reads the current encoder tick counts [left; right] from both motors
        function ticks = readTicks(obj)
            ticks = [readRotation(obj.mL); readRotation(obj.mR)];
        end


        % Sends power commands (-100 to +100) to the left and right motors
        function setPWM(obj, pwm)
            pwm = round(min(max(pwm(:), -obj.p.pwm_max), obj.p.pwm_max)) .* obj.p.motor_dir(:);
            obj.mL.Speed = pwm(1);   % set left motor power
            obj.mR.Speed = pwm(2);   % set right motor power
            start(obj.mL);           % tell left motor to run at that speed
            start(obj.mR);           % tell right motor to run at that speed
        end


        % Immediately stops both motors
        function stop(obj)
            stop(obj.mL);
            stop(obj.mR);
        end



        % Destructor: runs automatically when you clear/delete `hw` so motors don't keep spinning
        function delete(obj)
            try obj.stop(); catch, end   % tries to stop the motors even if the brick is disconnected 
        end
    end
end
