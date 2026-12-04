clear; clc; close all;

fprintf('LEGO EV3 Native Bluetooth Test\n');

%% Add repository paths
script_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(script_dir);
addpath(genpath(repo_dir));

fprintf('Repository: %s\n', repo_dir);

if isempty(which('hw_ev3'))
    error('hw_ev3.m is not accessible on the MATLAB path.');
end
if isempty(which('serialport'))
    error(['MATLAB serialport is unavailable. The LEGO Mindstorms support ' ...
        'package is not needed; serialport access requires Instrument Control Toolbox.']);
end

%% Initialize only the parameters required by the hardware interface
hw_params.ports = {'B', 'C'};
hw_params.motor_dir = [1 1];
hw_params.pwm_max = 100;

fprintf('\nEV3 Bluetooth serial devices:\n');
serial_ports = [dir('/dev/cu.EV3*'); dir('/dev/tty.EV3*')];
if isempty(serial_ports)
    fprintf('  No standard EV3 device path found; enter the path if known.\n');
else
    for i = 1:numel(serial_ports)
        fprintf('  /dev/%s\n', serial_ports(i).name);
    end
end

serial_path = strtrim(input( ...
    'Serial path (press Enter to auto-detect): ', 's'));

fprintf('\nConnecting to EV3 over Bluetooth...\n');
try
    if isempty(serial_path)
        hw = hw_ev3(hw_params, 'bt');
    else
        hw = hw_ev3(hw_params, 'bt', serial_path);
    end
catch ME
    fprintf(2, 'Connection failed:\n%s\n', ME.message);
    return;
end

% Deleting the interface stops the motors and closes the serial connection.
connection_cleanup = onCleanup(@() delete(hw));
fprintf('Bluetooth connection initialized.\n');

%% Inspect and test the hardware interface
fprintf('\nHardware interface: %s\n', class(hw));
disp(methods(hw));

fprintf('\nEncoder test\n');
for i = 1:10
    ticks = hw.readTicks();
    if ~isnumeric(ticks) || numel(ticks) ~= 2
        error('readTicks must return two numeric encoder values.');
    end

    fprintf('Reading %02d: ', i);
    disp(ticks(:).');
    pause(0.5);
end

fprintf('Encoder communication successful.\n');
hw.stop();
fprintf('Stop command sent; releasing Bluetooth connection.\n');
clear connection_cleanup hw;
