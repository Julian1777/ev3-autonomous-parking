function last = run_parking_camera(frameRotationDeg)
% USB camera preview + perception only. No robot/motor connection is opened.
% Optional rotation of the reported ground coordinates for this preview.
if nargin < 1
    frameRotationDeg = 0;
end
validateattributes(frameRotationDeg, {'numeric'}, {'real', 'finite', 'scalar'});
repo_dir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(repo_dir, 'config'));
params = load_system_params();
S = load(fullfile(repo_dir, 'robot_camera_calibration.mat'), 'cal');
cal = S.cal;
if frameRotationDeg ~= 0
    c = cosd(frameRotationDeg);
    s = sind(frameRotationDeg);
    rotation = [c, -s; s, c];
    cal.imageToRobot = projtform2d(blkdiag(rotation, 1) * cal.imageToRobot.A);
    cal.validGroundPolygon = cal.validGroundPolygon * rotation.';
end
cfg = parking_config();
cfg.cameraMount = validatestring(params.camera.mount, {'fixed', 'onboard'});
axisLabel = ' Robot forward (y = 0)';
if strcmp(cfg.cameraMount, 'fixed')
    axisLabel = ' Table X axis (Y = 0)';
end

cam = open_robot_camera(cal.imageSize);
camera_cleanup = onCleanup(@() delete(cam));

f = figure('Name', 'Moving camera perception - close to stop');
if frameRotationDeg ~= 0
    f.Name = sprintf('Camera frame check (%+.0f deg) - close to stop', frameRotationDeg);
end
ax1 = subplot(1, 2, 1);
ax2 = subplot(1, 2, 2);
state = [];
clock = tic;
last = [];
calibrationOutline = transformPointsInverse(cal.imageToRobot, cal.validGroundPolygon);
ground = cal.validGroundPolygon;
forward = linspace(min(ground(:, 1)), max(ground(:, 1)), 100).';
centerline = [forward, zeros(size(forward))];
inside = inpolygon(centerline(:, 1), centerline(:, 2), ground(:, 1), ground(:, 2));
centerline = transformPointsInverse(cal.imageToRobot, centerline(inside, :));

while isgraphics(f)
    I = getsnapshot(cam);
    stamp = toc(clock);  % host receipt time; not a hardware exposure timestamp
    [last, state, debug] = detect_parking_space(I, cal, cfg, state, stamp);
    if ~isgraphics(f)
        break;
    end

    imshow(debug.image, 'Parent', ax1);
    hold(ax1, 'on');
    plot(ax1, calibrationOutline(:, 1), calibrationOutline(:, 2), 'c--');
    if ~isempty(centerline)
        plot(ax1, centerline(:, 1), centerline(:, 2), 'b--', 'LineWidth', 2);
        text(ax1, centerline(end, 1), centerline(end, 2), axisLabel, ...
            'Color', 'b', 'BackgroundColor', 'white');
    end
    if ~last.slotDetected && ~isempty(debug.candidates)
        [~, best] = max(debug.candidates.Stage);
        rejected = debug.candidates.CornersRobot{best};
        if ~isempty(rejected)
            rejectedImage = transformPointsInverse(cal.imageToRobot, rejected([1:4 1], :));
            plot(ax1, rejectedImage(:, 1), rejectedImage(:, 2), 'm--');
        end
    end
    for k = 1:numel(last.slots)
        s = last.slots(k);
        Q = s.cornersImage;
        Q = [Q; Q(1, :)];
        colour = 'y';
        if strcmp(s.occupancy, 'occupied')
            colour = 'r';
        end
        if strcmp(s.occupancy, 'free')
            colour = 'g';
        end
        plot(ax1, Q(:, 1), Q(:, 2), colour, 'LineWidth', 2);
        label = sprintf('%s\nx %.1f cm, y %.1f cm', ...
            s.occupancy, 100*s.centreRobot(1), 100*s.centreRobot(2));
        text(ax1, mean(Q(1:4, 1)), mean(Q(1:4, 2)), label, ...
            'Color', colour, 'FontWeight', 'bold', 'BackgroundColor', 'black');
    end
    hold(ax1, 'off');
    title(ax1, strrep(last.status, '_', ' '));

    imshow(debug.mask, 'Parent', ax2);
    if ~last.slotDetected && ~isempty(debug.candidates)
        [~, best] = max(debug.candidates.Stage);
        title(ax2, debug.candidates.Result{best});
    else
        title(ax2, 'Dark tape and dark marks');
    end
    drawnow;
    % Integration point: pass `last` to Julian's planner here.
    % targetValid is NOT permission to move. Planner/controller checks are separate.
end

clear camera_cleanup;
if ~isempty(last) && frameRotationDeg == 0
    % Historical record only; do not load this as a live motion command.
    historicalResult = last;
    save('last_perception_record.mat', 'historicalResult');
end
end
