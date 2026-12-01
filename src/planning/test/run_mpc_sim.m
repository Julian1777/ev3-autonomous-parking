clear; clc; close all;

import casadi.*
test_dir = fileparts(mfilename('fullpath'));
mpc_dir  = fileparts(test_dir);
repo_dir = fileparts(fileparts(mpc_dir));

addpath(mpc_dir);
addpath(fullfile(repo_dir, 'config'));

params = load_system_params();
N            = params.mpc.N;
dt           = params.mpc.dt;
track_width  = params.robot.track_width;
wheel_radius = params.robot.wheel_radius;

% Initial state: [px; py; v; theta; omega] robot facing left
state = [0.0; 0.0; 0.0; pi; 0.0];

% coords returned by detect_parking_space.m 4x2 coordinates, heading
bay_corners = [-0.95, 0.25;   % Front-left
               -0.65, 0.25;   % Front-right
               -0.65, 0.65;   % Back-right
               -0.95, 0.65];  % Back-left

% Bay center, entrance midpoint, and inward heading (from perception)
x_center      = mean(bay_corners(:, 1));
y_center      = mean(bay_corners(:, 2));
entranceWorld = mean(bay_corners(1:2, :), 1); % Midpoint of open front edge
theta_bay     = pi/2;                         % Points from entrance INTO the bay

% Desired robot heading based on front vs reverse parking
if strcmpi(params.mpc.park_mode, 'reverse')
    target_heading = atan2(sin(theta_bay + pi), cos(theta_bay + pi));
else
    target_heading = theta_bay;
end

% stage 1 APPROACH standoff point in front of the bay entrance, aligned with target_heading
staging_xy = entranceWorld - params.mpc.standoff_dist * [cos(theta_bay), sin(theta_bay)];
goal_stage1 = [staging_xy(1); staging_xy(2); 0.0; target_heading; 0.0];

% stage 2 PARKING bay center
goal_park   = [x_center; y_center; 0.0; target_heading; 0.0];

stage = 'APPROACH';
target_pose = goal_stage1;
reference_traj = repmat(target_pose, 1, N + 1);

% Initialize MPC
mpc = MPCController(params);


num_steps = 180; % 18 seconds
traj      = zeros(5, num_steps + 1);
controls  = zeros(2, num_steps);
wheel_cmd = zeros(2, num_steps); % [omega_L; omega_R] in rad/s for Motion Control

traj(:, 1) = state;

u_prev = [0; 0]; % Initialize previous control input

for i = 1:num_steps
    % Switch from APPROACH to PARKING once aligned at the staging pose
    if strcmp(stage, 'APPROACH')
        pos_err = norm(state(1:2) - goal_stage1(1:2));
        ang_err = abs(atan2(sin(state(4) - target_heading), cos(state(4) - target_heading)));
        if pos_err < params.mpc.stage1_pos_tol && ang_err < params.mpc.stage1_ang_tol
            stage = 'PARKING';
            target_pose = goal_park;
            reference_traj = repmat(target_pose, 1, N + 1);
            fprintf('Switched to PARKING stage at step %d\n', i);
        end
    end

    % Solve MPC
    [u_opt, v_target, omega_cmd] = mpc.solve(state, reference_traj, u_prev);

    % Convert (v_target, omega_cmd) to Left/Right wheel angular velocities (rad/s)
    v_left  = v_target - (omega_cmd * track_width / 2);
    v_right = v_target + (omega_cmd * track_width / 2);
    wheel_cmd(:, i) = [v_left / wheel_radius; v_right / wheel_radius];

    % Step robot physics forward
    controls(:, i) = u_opt;
    state = rk4_step(state, u_opt, dt);
    traj(:, i + 1) = state;

    u_prev = u_opt;

    fprintf('Step %2d | Pos: (%.2f, %.2f) | Theta: %.2f rad | v: %.2f m/s | w: %.2f rad/s\n', ...
            i, state(1), state(2), state(4), state(3), omega_cmd);

    % Stop early once settled at the final parking pose
    if strcmp(stage, 'PARKING')
        final_pos_err = norm(state(1:2) - goal_park(1:2));
        final_ang_err = abs(atan2(sin(state(4) - target_heading), cos(state(4) - target_heading)));
        if final_pos_err < 0.005 && final_ang_err < deg2rad(1) && abs(state(3)) < 0.01
            traj      = traj(:, 1:i+1);
            controls  = controls(:, 1:i);
            wheel_cmd = wheel_cmd(:, 1:i);
            fprintf('Settled at target pose at step %d\n', i);
            break;
        end
    end
end

% plot results
robot_length = params.robot.length;
robot_width  = params.robot.width;

figure('Name', 'Box-Parking Trajectory'); hold on;

% Target parking bay
fill(bay_corners(:, 1), bay_corners(:, 2), [0.85, 0.95, 0.85], ...
     'EdgeColor', [0.1, 0.6, 0.1], 'LineWidth', 2, 'DisplayName', 'Parking Spot');

% Robot rectangle at start and final pose
L = robot_length / 2;
W = robot_width / 2;
local_box = [-L, -W; L, -W; L, W; -L, W; -L, -W]';

for idx = [1, size(traj, 2)]
    px = traj(1, idx);
    py = traj(2, idx);
    th = traj(4, idx);
    R_mat = [cos(th), -sin(th); sin(th), cos(th)];
    world_box = R_mat * local_box + [px; py];

    if idx == size(traj, 2)
        plot(world_box(1, :), world_box(2, :), 'b-', 'LineWidth', 2, 'DisplayName', 'Final Robot');
    else
        plot(world_box(1, :), world_box(2, :), 'k--', 'LineWidth', 1.2, 'DisplayName', 'Start Robot');
    end
end

% Trajectory, start, staging, and target
plot(traj(1, :), traj(2, :), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Trajectory');
scatter(traj(1, 1), traj(2, 1), 60, 'g', 'filled', 'DisplayName', 'Start');
scatter(goal_stage1(1), goal_stage1(2), 60, 'y', 'filled', 'MarkerEdgeColor', 'k', 'DisplayName', 'Staging');
scatter(goal_park(1), goal_park(2), 60, 'r', 'filled', 'DisplayName', 'Target');

xlabel('X (m)');
ylabel('Y (m)');
title('Robot Parking Path');
legend('Location', 'best');
grid on; axis equal;