function cfg = parking_config()
% Initial thresholds: tune with real free/occupied images before integration.
cfg.minComponentPixels = 250;
cfg.sizeTolerance = 0.18;
cfg.wallCoverage = 0.65;
cfg.maxOpeningCoverage = 0.40;
cfg.canonicalSize = 240;
cfg.darkContrast = 0.20;
cfg.saturationThreshold = 0.30;
cfg.occupiedBlobFraction = 0.005;
cfg.freeForegroundFraction = 0.002;
cfg.maxFreeEdgeFraction = 0.015;
cfg.requiredFrames = 4;
cfg.maxFrameGap = 0.6;             % seconds
cfg.associationDistance = 0.04;    % metres between consecutive observations
cfg.associationAngle = deg2rad(12);
cfg.validatedAppearance = false;  % Set true ONLY after the validation protocol.
% This is not general-purpose obstacle detection. White/transparent objects
% are not reliably detected. Use contrasting obstacles AND a visible black X.
end
