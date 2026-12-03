clear; clc; close all;

repo_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(repo_dir, 'config'));
addpath(fullfile(repo_dir, 'src', 'perception'));
addpath(fullfile(repo_dir, 'src', 'planning'));
addpath(fullfile(repo_dir, 'src', 'control'));

params = load_system_params();
dt = params.mpc.dt;

%% Perception setup
S = load('robot_camera_calibration.mat', 'cal');
cal = S.cal;
cfg = parking_config();
perc_state = [];
% cam = webcam(...); % TODO: set robot webcam

%% Planning setup
mpc = MPCController(params); %mpc controller setup, with 0,0 previous controls
u_prev = [0; 0];

%% Control / Hardware setup
mc_params = Motion_control_params();
mc = Motion_control_init(mc_params, [0; 0; 0]);
hw = hw_ev3(mc_params, 'usb');
state = [0.0; 0.0; 0.0; 0.0; 0.0]; % [px; py; v; theta; omega]

stage = 'SEARCHING';
bay_corners = [];
goal_stage1 = [];
goal_park = [];
target_heading = 0;

max_steps = 300;
traj = zeros(5, max_steps + 1);
traj(:, 1) = state;
t_start = tic;

for i = 1:max_steps
    loop_t = tic;

    % Read robot state from encoder odometry
    ticks = hw.readTicks();
    [mc, state] = Wheel_odemetry(mc, ticks, mc_params);
    robotPose = [state(1), state(2), state(4)];

    % Perception (only needed until target is latched)
    if strcmp(stage, 'SEARCHING')
        % I = snapshot(cam); % TODO: capture frame from robot camera
        timestamp = toc(t_start);
        [out, perc_state] = detect_parking_space(I, cal, cfg, perc_state, timestamp, robotPose);

        if out.targetValid
            bay_corners   = out.cornersWorld;
            entranceWorld = out.entranceWorld;
            x_center      = out.targetPoseWorld(1);
            y_center      = out.targetPoseWorld(2);
            theta_bay     = out.targetPoseWorld(3);

            if strcmpi(params.mpc.park_mode, 'reverse')
                target_heading = atan2(sin(theta_bay + pi), cos(theta_bay + pi));
            else
                target_heading = theta_bay;
            end

            % increase standoff distance if the robot is too close to the parking space, and needs more space to maneuver
            staging_xy  = entranceWorld - params.mpc.standoff_dist * [cos(theta_bay), sin(theta_bay)];
            goal_stage1 = [staging_xy(1); staging_xy(2); 0.0; target_heading; 0.0];
            goal_park   = [x_center; y_center; 0.0; target_heading; 0.0];

            stage = 'APPROACH';
            fprintf('Target locked. Switching to APPROACH.\n');
        else
            pause(max(0, dt - toc(loop_t)));
            continue;
        end
    end

    % ADJUST pos and ang error tolerances, if the robot makes too many small adjustments
    % Stage switching approach, parking, done
    if strcmp(stage, 'APPROACH')
        pos_err = norm(state(1:2) - goal_stage1(1:2));
        ang_err = abs(atan2(sin(state(4) - target_heading), cos(state(4) - target_heading)));
        if pos_err < params.mpc.stage1_pos_tol && ang_err < params.mpc.stage1_ang_tol
            stage = 'PARKING';
            fprintf('Aligned at staging pose. Switching to PARKING.\n');
        end
        active_goal = goal_stage1;
    elseif strcmp(stage, 'PARKING')
        final_pos_err = norm(state(1:2) - goal_park(1:2));
        final_ang_err = abs(atan2(sin(state(4) - target_heading), cos(state(4) - target_heading)));
        if final_pos_err < params.mpc.final_pos_tol && final_ang_err < params.mpc.final_ang_tol && abs(state(3)) < params.mpc.final_vel_tol
            stage = 'DONE';
            fprintf('Parking complete at step %d.\n', i);
            break;
        end
        active_goal = goal_park;
    end

    % Solve MPC
    reference_traj = repmat(active_goal, 1, params.mpc.N + 1);
    [u_opt, v_target, omega_cmd] = mpc.solve(state, reference_traj, u_prev);
    u_prev = u_opt;

    % Send wheel commands to robot
    a_cmd = min(max(u_opt(1), -mc_params.a_max), mc_params.a_max);
    w_cmd = min(max(u_opt(2), -mc_params.w_max), mc_params.w_max);
    mc.v_ref = min(max(mc.v_ref + a_cmd * mc_params.dt, -mc_params.v_max), mc_params.v_max);
    w_ref = Drive_inverse_kinematics(mc.v_ref, w_cmd, mc_params);
    [mc, pwm] = Wheel_velocity_controller(mc, w_ref, mc_params);
    hw.setPWM(pwm);

    traj(:, i + 1) = state;
    pause(max(0, dt - toc(loop_t)));
end

mc = Motion_control_stop(mc);
hw.stop();
