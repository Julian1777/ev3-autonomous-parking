function cal = calibrate_robot_camera(imageFile, pointFile, slotWidth, slotDepth, tapeWidth, cameraParams)
% pointFile: CSV with >=7 measured rows [x_forward_m, y_left_m].
% First >=4 rows are fit points; last 3 are independent check points.
% Click in exactly the CSV order. Robot MUST remain stationary during this step.
% Origin: midpoint between drive wheels projected onto the table.
% Width/depth: OUTER tape extents of a bay; tapeWidth: actual tape width.
narginchk(5, 6);
if nargin < 6, cameraParams = []; end
assert(all(isfinite([slotWidth slotDepth tapeWidth])) && ...
    all([slotWidth slotDepth tapeWidth] > 0), 'Measurements must be positive metres.');
assert(tapeWidth < min(slotWidth,slotDepth)/5, 'Check tape and bay dimensions.');
I = imread(imageFile);
if ~isempty(cameraParams)
    I = undistortImage(I,cameraParams,'OutputView','same');
end
xy = readmatrix(pointFile);
assert(size(xy,2)==2 && size(xy,1)>=7 && all(isfinite(xy(:))), ...
    'CSV must contain >=7 numeric rows and exactly 2 columns, without headers.');
n = size(xy,1); nFit = n-3;
assert(rank([xy(1:nFit,:) ones(nFit,1)])==3, 'Fit points must not be collinear.');
f = figure('Name','Robot camera calibration'); imshow(I); hold on;
uv = zeros(n,2);
for k=1:n
    title(sprintf('Click point %d: x=%.3f m forward, y=%.3f m left',k,xy(k,1),xy(k,2)));
    [u,v] = ginput(1);
    assert(~isempty(u),'Calibration cancelled.');
    uv(k,:)=[u v]; plot(u,v,'r+'); text(u,v,sprintf(' %d',k),'Color','red');
end
cal.imageToRobot = fitgeotform2d(uv(1:nFit,:),xy(1:nFit,:),'projective');
predicted = transformPointsForward(cal.imageToRobot,uv(nFit+1:end,:));
errors = vecnorm(predicted-xy(nFit+1:end,:),2,2);
disp(table((nFit+1:n).', xy(nFit+1:end,1), xy(nFit+1:end,2), ...
    predicted(:,1), predicted(:,2), errors, ...
    'VariableNames',{'Point','MeasuredX','MeasuredY','PredictedX','PredictedY','ErrorMetres'}));
assert(all(isfinite(errors)) && max(errors)<=0.01, ...
    'Check-point error exceeds 1 cm. Check clicks, ruler measurements or lens calibration.');
cal.imageSize = [size(I,1) size(I,2)];
cal.cameraParams = cameraParams;
cal.slotWidth = slotWidth; cal.slotDepth = slotDepth;
cal.tapeWidth = tapeWidth;
cal.maxCheckError = max(errors);
% Only accept ground geometry inside the region covered by calibration points.
h = convhull(xy(1:nFit,1),xy(1:nFit,2));
cal.validGroundPolygon = xy(h,:);
cal.frame = 'robot: x forward, y left, metres, radians CCW';
repo_dir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
save(fullfile(repo_dir, 'robot_camera_calibration.mat'), 'cal');
title('Calibration saved; do not change camera mounting, resolution or focus');
if isgraphics(f), drawnow; end
end
