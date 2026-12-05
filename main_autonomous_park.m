clear; clc; close all;

repo_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(repo_dir, 'config'));
addpath(fullfile(repo_dir, 'src', 'perception'));
addpath(fullfile(repo_dir, 'src', 'planning'));
addpath(fullfile(repo_dir, 'src', 'control'));

[traj, mc, stage] = runParking(repo_dir);

function [traj, mc, stage] = runParking(repo_dir)
params = load_system_params();
dt = params.mpc.dt;

%% Perception setup
S = load(fullfile(repo_dir, 'robot_camera_calibration.mat'), 'cal');
cal = S.cal;
cfg = parking_config();
cfg.cameraMount = validatestring(params.camera.mount, {'fixed', 'onboard'});
validateattributes(params.robot.initial_pose, {'numeric'}, ...
    {'real', 'finite', 'vector', 'numel', 3});
perc_state = [];
cam = open_robot_camera(cal.imageSize);
camera_cleanup = onCleanup(@() delete(cam));

%% Planning setup
mpc = MPCController(params); %mpc controller setup, with 0,0 previous controls
u_prev = [0; 0];
path_plot = openPathPlot();

%% Control / Hardware setup
mc_params = Motion_control_params();
mc = Motion_control_init(mc_params, params.robot.initial_pose);
hw = hw_ev3(mc_params, 'usb');
motor_cleanup = onCleanup(@() delete(hw));
state = [mc.pose(1:2); 0; mc.pose(3); 0]; % [px; py; v; theta; omega]

stage = 'SEARCHING';
goal_stage1 = [];
goal_park = [];
target_heading = 0;

max_steps = 300;
traj = zeros(5, max_steps + 1);
traj(:, 1) = state;
t_start = tic;
last_sample = NaN;
last_frame = NaN;
fprintf('Searching for a free bay. Motors stay stopped until a target is confirmed.\n');
fprintf('Camera: %s. Robot start [x y heading deg]: %.3f %.3f %.1f\n', ...
    cfg.cameraMount, state(1), state(2), rad2deg(state(4)));

for i = 1:max_steps
    if ~isgraphics(path_plot.figure)
        stage = 'STOPPED';
        break;
    end
    loop_t = tic;

    % Read robot state from encoder odometry
    ticks = hw.readTicks();
    sample_time = toc(t_start);
    sample_dt = sample_time - last_sample;
    if isnan(last_sample)
        sample_dt = dt;
    end
    last_sample = sample_time;
    [mc, state] = Wheel_odemetry(mc, ticks, mc_params, sample_dt);
    robotPose = [state(1), state(2), state(4)];

    % Perception (only needed until target is latched)
    if strcmp(stage, 'SEARCHING')
        I = getsnapshot(cam);
        timestamp = toc(t_start);
        [out, perc_state, debug] = detect_parking_space(I, cal, cfg, perc_state, timestamp, robotPose);
        fprintf('Search %03d: %s (%d/%d free frames, gap %.2f s)', ...
            i, out.status, perc_state.count, cfg.requiredFrames, timestamp - last_frame);
        if ~out.slotDetected && ~isempty(debug.candidates)
            [~, best] = max(debug.candidates.Stage);
            fprintf(' | %s', debug.candidates.Result{best});
            corners = debug.candidates.CornersRobot{best};
            if ~isempty(corners)
                fprintf(' | candidate %.1f x %.1f cm, forward extent %.1f to %.1f cm', ...
                    100 * debug.candidates.ShortSideMetres(best), ...
                    100 * debug.candidates.LongSideMetres(best), ...
                    100 * min(corners(:, 1)), 100 * max(corners(:, 1)));
            end
        elseif out.slotDetected
            [~, best] = max([out.slots.score]);
            slot = out.slots(best);
            fprintf(' | centre [%.1f, %.1f] cm, foreground %.3f, edge %.3f', ...
                100 * slot.centreRobot, slot.foregroundFraction, slot.edgeFraction);
        end
        fprintf('\n');
        last_frame = timestamp;

        if out.targetValid
            bay_outline = out.cornersWorld([1:4 1], :);
            set(path_plot.bay, 'XData', bay_outline(:, 1), 'YData', bay_outline(:, 2));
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
            fprintf('Staging goal [x y heading deg]: %.3f %.3f %.1f\n', ...
                goal_stage1(1), goal_stage1(2), rad2deg(goal_stage1(4)));
            fprintf('Parking goal [x y heading deg]: %.3f %.3f %.1f\n', ...
                goal_park(1), goal_park(2), rad2deg(goal_park(4)));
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
    end
    if strcmp(stage, 'PARKING')
        final_pos_err = norm(state(1:2) - goal_park(1:2));
        final_ang_err = abs(atan2(sin(state(4) - target_heading), cos(state(4) - target_heading)));
        if final_pos_err < params.mpc.final_pos_tol && final_ang_err < params.mpc.final_ang_tol && abs(state(3)) < params.mpc.final_vel_tol
            stage = 'DONE';
            fprintf('Parking complete at step %d.\n', i);
            break;
        end
        active_goal = goal_park;
    else
        active_goal = goal_stage1;
    end

    % Solve MPC
    % Express the target heading on the branch nearest the measured heading.
    heading_error = active_goal(4) - state(4);
    active_goal(4) = state(4) + atan2(sin(heading_error), cos(heading_error));
    reference_traj = repmat(active_goal, 1, params.mpc.N + 1);
    wheel_speed = mc_params.wheel_radius * mc.w_meas;
    try
        if any(abs(wheel_speed) > params.mpc.v_wheel_max + 1e-6) || ...
                abs(state(5)) > params.mpc.omega_max + 1e-6
            error('main_autonomous_park:SpeedOutsideMpcLimits', ...
                'Measured speeds exceed the MPC wheel limit %.3f m/s or yaw limit %.3f rad/s.', ...
                params.mpc.v_wheel_max, params.mpc.omega_max);
        end
        [u_opt, v_cmd, omega_cmd, predicted] = mpc.solve(state, reference_traj, u_prev);
    catch ME
        fprintf(2, ['MPC failed at step %d (%s), encoder interval %.3f s.\n' ...
            '  Ticks [%d %d], wheel speeds [%.3f %.3f] m/s.\n' ...
            '  State [x y v heading omega] = [%.3f %.3f %.3f %.3f %.3f].\n' ...
            '  Goal  [x y v heading omega] = [%.3f %.3f %.3f %.3f %.3f].\n'], ...
            i, stage, sample_dt, ticks, wheel_speed, state, active_goal);
        rethrow(ME);
    end
    u_prev = u_opt;

    % Send wheel commands to robot
    mc.v_ref = v_cmd;
    w_ref = Drive_inverse_kinematics(v_cmd, omega_cmd, mc_params);
    [mc, pwm] = Wheel_velocity_controller(mc, w_ref, mc_params);
    requested_wheel_speed = mc_params.wheel_radius * w_ref;
    fprintf(['Step %03d %-8s dt=%.3fs pose=[%.3f %.3f %.1f deg] ' ...
        'ticks=[%d %d] wheel measured=[%.3f %.3f] requested=[%.3f %.3f] m/s ' ...
        'yaw measured=%.3f requested=%.3f rad/s PWM=[%.1f %.1f]\n'], ...
        i, stage, sample_dt, state(1), state(2), rad2deg(state(4)), ...
        ticks, wheel_speed, requested_wheel_speed, state(5), omega_cmd, pwm);
    if isgraphics(path_plot.figure)
        updatePathPlot(path_plot, stage, state, active_goal, predicted, params.robot);
        drawnow limitrate;
    end
    if ~isgraphics(path_plot.figure)
        stage = 'STOPPED';
        break;
    end
    hw.setPWM(pwm);

    traj(:, i + 1) = state;
    pause(max(0, dt - toc(loop_t)));
end

mc = Motion_control_stop(mc);
hw.stop();
end

function h = openPathPlot()
h.figure = figure('Name', 'Live parking MPC — close to stop', 'NumberTitle', 'off');
h.axes = axes('Parent', h.figure);
hold(h.axes, 'on');
h.bay = plot(h.axes, NaN, NaN, 'k-', 'LineWidth', 2, 'DisplayName', 'Detected bay');
h.history = animatedline(h.axes, 'Color', [0.85 0.33 0.1], ...
    'LineWidth', 2, 'DisplayName', 'Encoder odometry');
h.predicted = plot(h.axes, NaN, NaN, 'b--', 'LineWidth', 2, ...
    'DisplayName', 'MPC prediction');
h.robot = plot(h.axes, NaN, NaN, '-', 'Color', [0.85 0.33 0.1], ...
    'LineWidth', 1, 'DisplayName', 'Estimated robot footprint');
h.goal = plot(h.axes, NaN, NaN, 'gx', 'MarkerSize', 10, 'LineWidth', 2, ...
    'DisplayName', 'Active goal');
h.heading = quiver(h.axes, NaN, NaN, NaN, NaN, 0, 'Color', [0.85 0.33 0.1], ...
    'MaxHeadSize', 1, 'HandleVisibility', 'off');
axis(h.axes, 'equal');
grid(h.axes, 'on');
xlabel(h.axes, 'World X (m)');
ylabel(h.axes, 'World Y (m)');
legend(h.axes, 'Location', 'best');
title(h.axes, 'Searching for a free bay');
end

function updatePathPlot(h, stage, state, goal, predicted, robot)
addpoints(h.history, state(1), state(2));
set(h.predicted, 'XData', predicted(1, :), 'YData', predicted(2, :));
set(h.goal, 'XData', goal(1), 'YData', goal(2));
theta = state(4);
R = [cos(theta), -sin(theta); sin(theta), cos(theta)];
body = R * [robot.length / 2 * [1 1 -1 -1 1]; ...
            robot.width / 2 * [1 -1 -1 1 1]] + state(1:2);
set(h.robot, 'XData', body(1, :), 'YData', body(2, :));
set(h.heading, 'XData', state(1), 'YData', state(2), ...
    'UData', robot.length / 2 * cos(theta), 'VData', robot.length / 2 * sin(theta));
goal_error = 100 * norm(goal(1:2) - state(1:2));
predicted_goal_error = 100 * norm(goal(1:2) - predicted(1:2, end));
title(h.axes, sprintf('%s | Goal distance: encoder %.1f cm, MPC horizon %.1f cm', ...
    stage, goal_error, predicted_goal_error));
end
