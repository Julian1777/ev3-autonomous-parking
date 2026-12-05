function params = load_system_params()
% LOAD_SYSTEM_PARAMS Central configuration for robot, MPC, and control parameters.

    %% Physical LEGO Mindstorms robot parameters (measure on actual hardware)
    params.robot.wheel_radius = 0.026; % m MEASURE
    params.robot.track_width  = 0.15; % m, distance between left and right wheels CHANGE
    params.robot.length       = 0.21;  % m, chassis length CHANGE
    params.robot.width        = 0.15;  % m, chassis width CHANGE

    %% Camera mount and robot start
    params.camera.mount = 'onboard'; % 'fixed' table camera or 'onboard'
    params.robot.initial_pose = [0; 0; 0]; % [world x (m); world y (m); CCW heading (rad)]

    %% Camera calibration (run run_robot_camera_calibration from anywhere)
    params.camera.image_size = [720 1280];   % [height width] of the LifeCam
    params.calibration.warmup_s = 3;         % s of live preview so auto-exposure settles
    params.calibration.image_file  = 'media/calibration/calibration_frame.png';
    params.calibration.points_file = 'src/perception/calibration_points.csv';
    % Measured parking bay (OUTER tape extents) and tape width, metres
    params.bay.slot_width = 0.18;
    params.bay.slot_depth = 0.26;
    params.bay.tape_width = 0.02;

    %% MPC horizon & timing
    params.mpc.N  = 35;  % Prediction steps (3.5 s lookahead at dt = 0.1 s)
    params.mpc.dt = 0.1; % Timestep in seconds (10 Hz control loop)

    %% MPC physical constraints
    params.mpc.v_wheel_max = 0.30; % m/s, max linear speed of each wheel
    params.mpc.a_wheel_max = 0.45; % m/s^2, max linear acceleration of each wheel
    params.mpc.omega_max   = 2.0;  % rad/s, max robot angular velocity
    params.mpc.alpha_max   = 3.0;  % rad/s^2, max robot angular acceleration

    %% MPC cost weights
    % State weights: [px, py, v, theta, omega]
    params.mpc.Q = diag([60.0, 210.0, 0.8, 1.0, 0.5]);
    % Control effort weights: [a, alpha]
    params.mpc.R = diag([0.5, 0.5]);
    % Jerk (control rate) penalty weights: [delta_a, delta_alpha]
    params.mpc.R_jerk = diag([2500.0, 30.0]);

    %% Two-stage parking parameters
    params.mpc.park_mode       = 'front';      % 'front' or 'reverse'
    params.mpc.standoff_dist   = 0.30;         % m, distance in front of bay entrance for Stage 1
    params.mpc.stage1_pos_tol  = 0.05;         % m, position tolerance to switch to Stage 2
    params.mpc.stage1_ang_tol  = deg2rad(10);  % rad, heading tolerance to switch to Stage 2
    params.mpc.final_pos_tol   = 0.03;         % m, position tolerance for parking complete
    params.mpc.final_ang_tol   = deg2rad(5);   % rad, heading tolerance for parking complete
    params.mpc.final_vel_tol   = 0.02;         % m/s, speed tolerance for parking complete
end
