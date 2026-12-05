clear; clc; close all;

fprintf('LEGO EV3 USB Connection Test\n');

script_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(script_dir);
addpath(fullfile(repo_dir, 'config'));
addpath(fullfile(script_dir, 'control'));

testUsbConnection(Motion_control_params());

function testUsbConnection(hw_params)
    fprintf('Connecting to EV3 over USB...\n');
    hw = hw_ev3(hw_params, 'usb');
    connection_cleanup = onCleanup(@() delete(hw));
    hw.stop(false);
    fprintf('USB connection initialized.\n');

    fprintf('Reading wheel encoders on ports %s and %s.\n', hw_params.ports{:});
    moved = false(2, 2);
    wheel_names = {'left', 'right'};
    for wheel = 1:2
        if wheel > 1
            fprintf('Release both wheels and wait for the next prompt.\n');
            pause(2);
        end
        baseline = hw.readTicks();
        fprintf('Turn only the physical %s wheel by hand now.\n', wheel_names{wheel});
        for i = 1:10
            pause(1);
            ticks = hw.readTicks();
            validateattributes(ticks, {'numeric'}, {'real', 'finite', 'size', [2 1]});
            fprintf('Reading %02d: %d %d\n', i, ticks);
            moved(:, wheel) = moved(:, wheel) | (ticks ~= baseline);
        end
        detected_ports = hw_params.ports(moved(:, wheel));
        if isempty(detected_ports)
            fprintf('No port registered movement during the %s-wheel check.\n', wheel_names{wheel});
        else
            fprintf('%s wheel check detected movement on port(s) %s.\n', ...
                wheel_names{wheel}, strjoin(detected_ports, ', '));
        end
    end

    hw.stop();
    clear connection_cleanup;
    if all(diag(moved))
        fprintf('Both encoders registered movement on the configured ports.\n');
        if moved(1, 2) || moved(2, 1)
            fprintf('Extra movement was also detected. Hold the other wheel still to verify isolation.\n');
        end
    elseif isequal(moved, logical(fliplr(eye(2))))
        warning('test_connection:ReversedWheelPorts', ...
            'Both encoders responded. Observed mapping was left=%s, right=%s.', ...
            hw_params.ports{2}, hw_params.ports{1});
    else
        warning('test_connection:WheelMappingUnconfirmed', ...
            'The test could not confirm one encoder per physical wheel.');
    end
end
