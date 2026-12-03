clear; clc; close all;

repo_dir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(repo_dir, 'src', 'perception'));

img_path = 'PATH TO IMAGE';
I = imread(img_path);
[H, W, ~] = size(I);

scale = 1.5 / W;
T = [scale, 0, -W/2 * scale; ...
     0, -scale, H/2 * scale; ...
     0, 0, 1];

cal.imageToRobot = projtform2d(T);
imageCorners = [1 1; W 1; W H; 1 H];
cal.validGroundPolygon = transformPointsForward(cal.imageToRobot, imageCorners);
cal.imageSize    = [H, W];
cal.cameraParams = [];
cal.slotWidth  = 0.30;
cal.slotDepth  = 0.40;
cal.tapeWidth  = 0.025;

cfg = parking_config();
cfg.requiredFrames = 1;
cfg.validatedAppearance = true;

[out, ~, debug] = detect_parking_space(I, cal, cfg, [], 0.1, [0, 0, 0]);

fprintf('Status: %s | Detected: %d | Slots: %d\n', out.status, out.slotDetected, numel(out.slots));
if out.targetValid
    fprintf('Target World: [%.3f, %.3f, %.1f deg]\n', out.targetPoseWorld(1), out.targetPoseWorld(2), rad2deg(out.targetPoseWorld(3)));
end

components = bwconncomp(debug.mask);
componentStats = regionprops(components, 'Area', 'BoundingBox');
fprintf('Components after cleanup: %d\n', components.NumObjects);
for k = 1:numel(componentStats)
    fprintf('  Component %d: %d px, bbox [%.0f %.0f %.0f %.0f]\n', ...
        k, componentStats(k).Area, componentStats(k).BoundingBox);
end

figure('Name', 'Parking detector diagnostics', 'NumberTitle', 'off');
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
imshow(debug.image);
hold on;
for k = 1:numel(out.slots)
    c = out.slots(k).cornersImage;
    plot([c(:,1); c(1,1)], [c(:,2); c(1,2)], 'g-', 'LineWidth', 2);
end
title(sprintf('Detected slots: %d | Status: %s', numel(out.slots), out.status));

nexttile;
imshow(debug.gray, []);
title(sprintf('Median-filtered grayscale | threshold %.3f', debug.threshold));

nexttile;
imshow(debug.thresholdMask);
title('Dark-pixel threshold, before cleanup');

nexttile;
imshow(debug.mask);
hold on;
for k = 1:numel(componentStats)
    box = componentStats(k).BoundingBox;
    rectangle('Position', box, 'EdgeColor', 'y', 'LineWidth', 1);
    text(box(1), box(2), sprintf('%d px', componentStats(k).Area), ...
        'Color', 'yellow', 'BackgroundColor', 'black', 'FontSize', 8);
end
title(sprintf('Cleaned mask and connected components (%d)', components.NumObjects));
