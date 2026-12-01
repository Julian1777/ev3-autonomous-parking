function last = run_parking_camera()
% USB camera preview + perception only. No robot/motor connection is opened.
S = load('robot_camera_calibration.mat', 'cal');
cal = S.cal;
cfg = parking_config();

names = webcamlist;
assert(~isempty(names), 'No webcam found. Check USB and MATLAB webcam support package.');
[index, ok] = listdlg('PromptString', 'Choose the ROBOT camera, not the laptop camera', ...
    'ListString', names, 'SelectionMode', 'single');
assert(ok, 'Camera selection cancelled.');

cam = webcam(index);
wanted = sprintf('%dx%d', cal.imageSize(2), cal.imageSize(1));
assert(any(strcmp(cam.AvailableResolutions, wanted)), ...
    'Camera does not support the calibrated image resolution.');
cam.Resolution = wanted;

f = figure('Name', 'Moving camera perception - close to stop');
ax1 = subplot(1, 2, 1);
ax2 = subplot(1, 2, 2);
state = [];
clock = tic;
last = [];

while isgraphics(f)
    I = snapshot(cam);
    stamp = toc(clock);  % host receipt time; not a hardware exposure timestamp
    [last, state, debug] = detect_parking_space(I, cal, cfg, state, stamp);
    if ~isgraphics(f)
        break;
    end

    imshow(debug.image, 'Parent', ax1);
    hold(ax1, 'on');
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
        text(ax1, mean(Q(1:4, 1)), mean(Q(1:4, 2)), s.occupancy, ...
            'Color', colour, 'FontWeight', 'bold', 'BackgroundColor', 'black');
    end
    hold(ax1, 'off');
    title(ax1, strrep(last.status, '_', ' '));

    imshow(debug.mask, 'Parent', ax2);
    title(ax2, 'Dark tape and dark marks');
    drawnow;
    % Integration point: pass `last` to Julian's planner here.
    % targetValid is NOT permission to move. Planner/controller checks are separate.
end

clear cam;
if ~isempty(last)
    % Historical record only; do not load this as a live motion command.
    historicalResult = last;
    save('last_perception_record.mat', 'historicalResult');
end
end
