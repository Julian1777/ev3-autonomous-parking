function selftest_parking()
% Synthetic checks for the actual MATLAB detector.

cfg = parking_config();
H = 480;
W = 640;
uv = [1 1; W 1; W H; 1 H];
xy = [(H - uv(:, 2)) * .001, (W/2 - uv(:, 1)) * .001];

cal.imageToRobot = fitgeotform2d(uv, xy, 'projective');
cal.imageSize = [H W];
cal.cameraParams = [];
cal.slotWidth = .200;
cal.slotDepth = .300;
cal.tapeWidth = .010;
cal.validGroundPolygon = xy;

I = ones(H, W, 3);
I(100:110, 200:400, :) = .05;
I(100:400, 200:210, :) = .05;
I(100:400, 390:400, :) = .05;

s = [];
for k = 1:cfg.requiredFrames
    [out, s] = detect_parking_space(I, cal, cfg, s, k * .1);
end
assert(out.targetValid, 'Free U not detected/confirmed.');
assert(norm(out.targetPoseRobot(1:2) - [.230 .020]) < .015, 'Wrong robot coordinates.');
assert(abs(out.targetPoseRobot(3)) < .05, 'Wrong entrance heading.');

J = I;
J(200:240, 270:310, :) = .05;
[out, s] = detect_parking_space(J, cal, cfg, s, .5);
assert(~out.targetValid && strcmp(out.status, 'occupied'), 'Obstacle not rejected.');

% A black X should also count as occupied, without an X-specific classifier.
J = I;
for q = 0:60
    J(200 + q, 260 + q:264 + q, :) = .05;
    J(200 + q, 320 - q:324 - q, :) = .05;
end
[out, ~] = detect_parking_space(J, cal, cfg, [], .1);
assert(strcmp(out.status, 'occupied'), 'X not rejected.');

[out, ~] = detect_parking_space(ones(H, W, 3), cal, cfg, [], .1);
assert(~out.slotDetected, 'Blank image generated a bay.');

s = [];
for k = 1:4
    [out, s] = detect_parking_space(I, cal, cfg, s, k * .1, [1 2 pi/2]);
end
assert(norm(out.targetPoseWorld(1:2) - [.980 2.230]) < .015, 'Wrong world transform.');
assert(abs(out.targetPoseWorld(3) - pi/2) < .05, 'Wrong world heading.');

[out, ~] = detect_parking_space(I, cal, cfg, s, 2, [1 2 pi/2]);
assert(~out.targetValid, 'Stale temporal history was reused.');

failed = false;
try
    detect_parking_space(I(1:end-1, :, :), cal, cfg, [], .1);
catch
    failed = true;
end
assert(failed, 'Changed resolution was not rejected.');

% Fixed-camera geometry must stay in the table frame as the robot pose changes.
cfg.cameraMount = 'fixed';
s = [];
for k = 1:cfg.requiredFrames
    pose = [.10, -.05, pi/2];
    if k < cfg.requiredFrames
        pose(1) = pose(1) - .08 * (cfg.requiredFrames - k);
    end
    [out, s] = detect_parking_space(I, cal, cfg, s, k * .1, pose);
end
assert(out.targetValid && strcmp(out.frame, 'world'), 'Fixed-camera target did not lock.');
assert(norm(out.targetPoseWorld(1:2) - [.230 .020]) < .015, 'Fixed-camera bay moved with robot pose.');
assert(norm(out.targetPoseRobot(1:2) - [.070 -.130]) < .015, 'Wrong fixed-camera robot-relative pose.');
assert(abs(out.targetPoseRobot(3) + pi/2) < .05, 'Wrong fixed-camera robot-relative heading.');

fprintf('Synthetic MATLAB checks passed. Validate with real objects next.\n');
end
