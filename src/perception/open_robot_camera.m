function cam = open_robot_camera(imageSize)
% Open the external LifeCam at [height width] using Image Acquisition Toolbox.
if nargin < 1
    imageSize = [720 1280];
end
info = imaqhwinfo('macvideo');
matches = contains({info.DeviceInfo.DeviceName}, 'LifeCam', 'IgnoreCase', true);
assert(nnz(matches) == 1, 'Connect one Microsoft LifeCam over USB.');
device = info.DeviceInfo(matches);
resolution = sprintf('_%dx%d', imageSize(2), imageSize(1));
index = find(endsWith(device.SupportedFormats, resolution), 1);
assert(~isempty(index), 'The LifeCam does not support resolution %s.', resolution(2:end));

cam = videoinput('macvideo', device.DeviceID, device.SupportedFormats{index});
cam.ReturnedColorSpace = 'rgb';
end
