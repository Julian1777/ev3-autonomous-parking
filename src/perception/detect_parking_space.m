function [out, state, debug] = detect_parking_space(I, cal, cfg, state, timestamp, robotPose)
% Single-frame perception using a calibrated ground plane.
% cfg.cameraMount='fixed' means the homography already maps directly to world.
% robotPose OPTIONAL: synchronized [worldX worldY worldYaw].
% Slot geometry uses out.frame, including the legacy *Robot field names.
% state: [] on first frame, then pass the returned state on each call.
% timestamp: monotonic capture time in seconds (e.g. toc(clock)).
% Returns all candidate statuses; target only after stable free observations.
% No motor commands. Target is a geometric suggestion for the planner.
if nargin < 6
    robotPose = [];
end
assert(isscalar(timestamp) && isfinite(timestamp), 'Invalid timestamp.');
fixedCamera = isfield(cfg, 'cameraMount') && strcmp(cfg.cameraMount, 'fixed');

if ~isempty(robotPose)
    assert(numel(robotPose) == 3 && all(isfinite(robotPose(:))), 'Invalid robot pose.');
    robotPose = reshape(robotPose, 1, 3);
end

assert(isequal([size(I, 1) size(I, 2)], cal.imageSize), ...
    'Resolution changed. Recalibrate or restore the calibrated resolution.');

if ~isempty(cal.cameraParams)
    I = undistortImage(I, cal.cameraParams, 'OutputView', 'same');
end
I = im2double(I);
if size(I, 3) == 1
    I = repmat(I, 1, 1, 3);
end

G = medfilt2(rgb2gray(I), [3 3]);
threshold = graythresh(G);
thresholdMask = G < threshold;
BW = thresholdMask;
BW = bwareaopen(BW, 25);
BW = imclose(BW, strel('square', 3));
CC = bwconncomp(BW);

slots = struct('cornersRobot', {}, 'cornersImage', {}, 'entranceRobot', {}, ...
    'centreRobot', {}, 'heading', {}, 'occupancy', {}, 'foregroundFraction', {}, ...
    'largestBlobFraction', {}, 'edgeFraction', {}, 'score', {});
N = cfg.canonicalSize;
candidateStage = zeros(CC.NumObjects, 1);
candidateSize = nan(CC.NumObjects, 2);
candidateCorners = cell(CC.NumObjects, 1);

for k = 1:CC.NumObjects
    pix = CC.PixelIdxList{k};
    if numel(pix) < cfg.minComponentPixels
        continue;
    end
    candidateStage(k) = 1;
    [rr, cc] = ind2sub(size(BW), pix);

    % A clipped tape component cannot certify a fully visible bay.
    if min(rr) <= 3 || min(cc) <= 3 || max(rr) >= size(BW, 1) - 2 || max(cc) >= size(BW, 2) - 2
        continue;
    end

    % Transform just the convex hull, not every component pixel.
    if max(cc) - min(cc) < 3 || max(rr) - min(rr) < 3
        continue;
    end
    if rank([double(cc) - mean(cc), double(rr) - mean(rr)]) < 2
        continue;
    end

    h = convhull(double(cc), double(rr));
    ground = transformPointsForward(cal.imageToRobot, [cc(h), rr(h)]);
    if any(~isfinite(ground(:)))
        continue;
    end

    [Q, dims] = minimum_rectangle(ground);
    candidateStage(k) = 2;
    candidateSize(k, :) = sort(dims);
    candidateCorners{k} = Q;
    expected = sort([cal.slotWidth cal.slotDepth]);
    if any(abs(sort(dims) - expected) ./ expected > cfg.sizeTolerance)
        continue;
    end
    candidateStage(k) = 3;
    if ~all(inpolygon(Q(:, 1), Q(:, 2), cal.validGroundPolygon(:, 1), cal.validGroundPolygon(:, 2)))
        continue;
    end

    imageQ = transformPointsInverse(cal.imageToRobot, Q);
    if any(imageQ(:, 1) < 4 | imageQ(:, 1) > size(I, 2) - 3 | ...
           imageQ(:, 2) < 4 | imageQ(:, 2) > size(I, 1) - 3)
        continue;
    end
    candidateStage(k) = 4;

    canonical = [1 1; N 1; N N; 1 N];
    H = fitgeotform2d(imageQ, canonical, 'projective');
    patch = imwarp(I, H, 'OutputView', imref2d([N N]), 'FillValues', 1);
    % Use ALL dark pixels for occupancy, not only the tape component.
    tape = imwarp(BW, H, 'nearest', 'OutputView', imref2d([N N]), 'FillValues', 0);

    sx = max(2, ceil(1.4 * cal.tapeWidth / dims(1) * N));
    sy = max(2, ceil(1.4 * cal.tapeWidth / dims(2) * N));
    if max(sx, sy) > N / 4
        continue;
    end

    coverage = [mean(any(tape(1:sy, :), 1)), ...
                mean(any(tape(:, end-sx+1:end), 2)), ...
                mean(any(tape(end-sy+1:end, :), 1)), ...
                mean(any(tape(:, 1:sx), 2))];
    [opening, side] = min(coverage);
    closed = coverage(setdiff(1:4, side));
    if min(closed) < cfg.wallCoverage || opening > cfg.maxOpeningCoverage
        continue;
    end
    candidateStage(k) = 5;

    % Measure the actual opening-to-back depth to reject swapped dimensions.
    if side == 1 || side == 3
        measured = [dims(1) dims(2)];
    else
        measured = [dims(2) dims(1)];
    end
    if any(abs(measured - [cal.slotWidth cal.slotDepth]) ./ [cal.slotWidth cal.slotDepth] > cfg.sizeTolerance)
        continue;
    end
    candidateStage(k) = 6;

    % Exclude tape itself. This leaves a small untested band near walls.
    insetX = ceil((cal.tapeWidth + 0.003) / dims(1) * N);
    insetY = ceil((cal.tapeWidth + 0.003) / dims(2) * N);
    inner = patch(insetY+1:end-insetY, insetX+1:end-insetX, :);
    gray = rgb2gray(inner);
    hsv = rgb2hsv(inner);

    % Estimate the light floor from the brightest quartile. A globally dark
    % interior is treated as occupied, not normalized into a free floor.
    values = sort(gray(:));
    floorLevel = values(max(1, round(.80 * numel(values))));
    foreground = gray < max(0.45, floorLevel - cfg.darkContrast) | ...
                 hsv(:, :, 2) > cfg.saturationThreshold;
    foreground = bwareaopen(foreground, 4);

    blobs = regionprops(foreground, 'Area');
    largest = 0;
    if ~isempty(blobs)
        largest = max([blobs.Area]) / numel(foreground);
    end
    fraction = nnz(foreground) / numel(foreground);
    graySpread = max(gray(:)) - min(gray(:));

if graySpread <= 1e-10
    E = false(size(gray));
else
    E = edge(gray, 'Canny');
end

edgeFraction = nnz(E) / numel(E);

    if largest >= cfg.occupiedBlobFraction
        occupancy = 'occupied';
    elseif fraction <= cfg.freeForegroundFraction && edgeFraction <= cfg.maxFreeEdgeFraction ...
            && floorLevel > 0.55
        occupancy = 'free';
    else
        occupancy = 'unknown';
    end

    sideEnds = [1 2; 2 3; 3 4; 4 1];
    entrance = mean(Q(sideEnds(side, :), :), 1);
    centre = mean(Q, 1);
    d = centre - entrance;

    s.cornersRobot = Q;
    s.cornersImage = imageQ;
    s.entranceRobot = entrance;
    s.centreRobot = centre;
    s.heading = atan2(d(2), d(1));
    s.occupancy = occupancy;
    s.foregroundFraction = fraction;
    s.largestBlobFraction = largest;
    s.edgeFraction = edgeFraction;
    s.score = mean(closed) - opening; % heuristic, not a probability
    slots(end+1) = s; %#ok<AGROW>
end

out.timestamp = timestamp;
out.frame = 'robot';
if fixedCamera
    out.frame = 'world';
end
out.units = 'metres/radians';
out.slots = slots;
out.slotDetected = ~isempty(slots);
out.targetValid = false;
out.targetPoseRobot = [NaN NaN NaN];
out.targetPoseWorld = [NaN NaN NaN];
out.entranceRobot = [NaN NaN];
out.entranceWorld = [NaN NaN];
out.cornersWorld = nan(4, 2);
out.status = 'searching';
out.motionAuthorized = false;

if isempty(state)
    state = struct('count', 0, 'position', [NaN NaN], 'angle', NaN, 'time', -Inf, 'frame', 'none');
end

free = find(strcmp({slots.occupancy}, 'free'));
if isempty(free)
    state.count = 0;
    if ~isempty(slots)
        if all(strcmp({slots.occupancy}, 'occupied'))
            out.status = 'occupied';
        else
            out.status = 'unknown';
        end
    end
else
    % Choose nearest visible free candidate. No persistent global map here.
    origin = [0 0];
    if fixedCamera && ~isempty(robotPose)
        origin = robotPose(1:2);
    end
    distances = arrayfun(@(j) norm(slots(j).entranceRobot - origin), free);
    [~, i] = min(distances);
    chosen = slots(free(i));
    pos = chosen.centreRobot;
    angle = chosen.heading;
    associationFrame = 'robot';
    world = [NaN NaN NaN];
    entranceW = [NaN NaN];
    cornersW = nan(4, 2);

    if fixedCamera
        world = [pos angle];
        entranceW = chosen.entranceRobot;
        cornersW = chosen.cornersRobot;
        associationFrame = 'world';
    elseif ~isempty(robotPose)
        R = [cos(robotPose(3)) -sin(robotPose(3)); sin(robotPose(3)) cos(robotPose(3))];
        pos = (R * pos')' + robotPose(1:2);
        angle = wrap_angle(angle + robotPose(3));
        world = [pos angle];
        entranceW = (R * chosen.entranceRobot')' + robotPose(1:2);
        cornersW = (R * chosen.cornersRobot')' + robotPose(1:2);
        associationFrame = 'world';
    end

    dt = timestamp - state.time;
    same = strcmp(state.frame, associationFrame) && dt > 0 && dt <= cfg.maxFrameGap && ...
        norm(pos - state.position) <= cfg.associationDistance && ...
        abs(wrap_angle(angle - state.angle)) <= cfg.associationAngle;

    if same
        state.count = state.count + 1;
    else
        state.count = 1;
    end
    state.position = pos;
    state.angle = angle;
    state.time = timestamp;
    state.frame = associationFrame;
    out.status = 'confirming_free';

    if state.count >= cfg.requiredFrames
        out.targetValid = true;
        out.status = 'free_target';
        if fixedCamera && ~isempty(robotPose)
            c = cos(robotPose(3));
            s = sin(robotPose(3));
            worldToRobot = [c, -s; s, c]; % Applied to row vectors.
            out.targetPoseRobot = [(pos - robotPose(1:2)) * worldToRobot, ...
                wrap_angle(angle - robotPose(3))];
            out.entranceRobot = (entranceW - robotPose(1:2)) * worldToRobot;
        elseif ~fixedCamera
            out.targetPoseRobot = [chosen.centreRobot chosen.heading];
            out.entranceRobot = chosen.entranceRobot;
        end
        out.targetPoseWorld = world;
        out.entranceWorld = entranceW;
        out.cornersWorld = cornersW;
    end
end

% Raw coordinates are intentionally not averaged across moving robot frames.
% Temporal confirmation reduces flicker but is NOT a global slot tracker.
debug.image = I;
debug.gray = G;
debug.threshold = threshold;
debug.thresholdMask = thresholdMask;
debug.mask = BW;
stageLabels = {'clipped or degenerate', 'dimensions out of tolerance', ...
    'outside calibrated area or frame', 'tape outline incomplete', ...
    'opening on wrong side', 'detected'};
acceptedForCheck = candidateStage > 0;
debug.candidates = table(candidateStage(acceptedForCheck), ...
    candidateSize(acceptedForCheck, 1), candidateSize(acceptedForCheck, 2), ...
    reshape(stageLabels(candidateStage(acceptedForCheck)), [], 1), ...
    candidateCorners(acceptedForCheck), ...
    'VariableNames', {'Stage', 'ShortSideMetres', 'LongSideMetres', 'Result', 'CornersRobot'});
end

function [Q, dims] = minimum_rectangle(P)
h = convhull(P(:, 1), P(:, 2));
P = P(h(1:end-1), :);
D = P([2:end 1], :) - P;
angles = unique(mod(atan2(D(:, 2), D(:, 1)), pi/2));
best = Inf;
Q = [];
dims = [];
for a = reshape(angles, 1, [])
    R = [cos(a) -sin(a); sin(a) cos(a)];
    Z = P * R;
    lo = min(Z, [], 1);
    hi = max(Z, [], 1);
    d = hi - lo;
    if prod(d) < best
        best = prod(d);
        dims = d;
        Q = [lo; hi(1) lo(2); hi; lo(1) hi(2)] * R';
    end
end
end

function a = wrap_angle(a)
a = atan2(sin(a), cos(a));
end
