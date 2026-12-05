function cal = run_robot_camera_calibration()
% One-command recalibration of the robot's onboard LifeCam.
% Settings come from config/load_system_params.m (bay size, tape width,
% image size, warm-up time, file locations). Run from anywhere:
%   cal = run_robot_camera_calibration();
% Steps: 1) live preview so auto-exposure settles, 2) save that frame,
% 3) click the calibration points in the order of calibration_points.csv.
% The robot must stay still and must not be moved during the whole run.

repo_dir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(repo_dir, 'config'));
addpath(fullfile(repo_dir, 'src', 'perception'));

params = load_system_params();
calib = params.calibration;
bay = params.bay;

imageFile = fullfile(repo_dir, calib.image_file);
pointFile = fullfile(repo_dir, calib.points_file);
if ~isfolder(fileparts(imageFile))
    mkdir(fileparts(imageFile));
end

%% Live preview while the camera's auto-exposure settles
cam = open_robot_camera(params.camera.image_size);
camera_cleanup = onCleanup(@() delete(cam));

f = figure('Name', 'Calibration preview - keep robot still');
ax = axes('Parent', f);
fprintf('Live preview for %.0f s so the exposure settles. Keep the robot still.\n', ...
    calib.warmup_s);
clock = tic;
while toc(clock) < calib.warmup_s
    if ~isgraphics(f)
        error('run_robot_camera_calibration:PreviewClosed', ...
            'Preview window closed before the frame was saved. Nothing was calibrated.');
    end
    I = getsnapshot(cam);
    imshow(I, 'Parent', ax);
    drawnow limitrate;
end

%% Save the settled frame and release the camera
I = getsnapshot(cam);
imwrite(I, imageFile);
fprintf('Saved calibration frame: %s\n', imageFile);
clear camera_cleanup;
close(f);

%% Click the points and fit the calibration
cal = calibrate_robot_camera(imageFile, pointFile, ...
    bay.slot_width, bay.slot_depth, bay.tape_width);
fprintf('Calibration saved to robot_camera_calibration.mat (max check error %.1f mm).\n', ...
    1000 * cal.maxCheckError);
end
