function result = test_parking_photo(imageFile)
% Single-frame inspection. Four-frame confirmation cannot occur in this test.
S = load('robot_camera_calibration.mat', 'cal');
cfg = parking_config();
[result, ~, debug] = detect_parking_space(imread(imageFile), S.cal, cfg, [], 0);

figure('Name', 'Single image - not temporal validation');
subplot(1, 2, 1);
imshow(debug.image);
hold on;
for k = 1:numel(result.slots)
    Q = result.slots(k).cornersImage;
    plot(Q([1:4 1], 1), Q([1:4 1], 2), 'g-', 'LineWidth', 2);
    text(mean(Q(:, 1)), mean(Q(:, 2)), result.slots(k).occupancy, ...
        'Color', 'red', 'BackgroundColor', 'white');
end

subplot(1, 2, 2);
imshow(debug.mask);
title('Threshold mask');

disp(result);
for k = 1:numel(result.slots)
    disp(result.slots(k));
end
end
