%% High-Level AESA Radar Baseline (Radar + Sensor Fusion Toolboxes)
clear; clc; close all;

%% 1. Scenario & Two Air Targets (NED: X = North, Y = East, Z = Down)
dwellRate = 40; % 40 Hz (25 ms per dwell)
scene     = trackingScenario('UpdateRate', dwellRate, 'StopTime', 40);

radarPlat = platform(scene); % Stationary ground radar at [0, 0, 0]

% Both aircraft stay inside +/-30 deg azimuth and +12 to +28 deg elevation
tgt1 = platform(scene);
tgt1.Trajectory = waypointTrajectory([8500 -3200 -2000; 4500 2200 -2000], [0 40]);

tgt2 = platform(scene);
tgt2.Trajectory = waypointTrajectory([7200 2800 -2500; 4200 -2200 -2500], [0 40]);

%% 2. Built-In Electronically Scanned AESA Radar & GNN Tracker
radar = radarDataGenerator(1, ...
    'ScanMode', 'Electronic', ...
    'FieldOfView', [6; 60], ...
    'UpdateRate', dwellRate, ...
    'ReferenceRange', 15000, ...
    'ReferenceRCS', 10, ...
    'FalseAlarmRate', 1e-6, ...
    'HasElevation', true, ...
    'DetectionCoordinates', 'Body');

% Thresholds in dwell steps (40 Hz, max allowed value = 50):
% Confirm on 2 hits within 35 dwells (0.875 s); delete after 45 missed dwells (1.125 s)
tracker = trackerGNN( ...
    'FilterInitializationFcn', @initcvekf, ...
    'AssignmentThreshold', 250, ...
    'ConfirmationThreshold', [2 35], ...
    'DeletionThreshold', [45 45]);

%% 3. Built-In Tactical Display (theaterPlot)
tp          = theaterPlot('XLimits', [-1000 11000], 'YLimits', [-6000 6000], 'ZLimits', [-4000 500]);
covPlotter  = coveragePlotter(tp, 'DisplayName', 'AESA Beam', 'Color', 'g');
platPlotter = platformPlotter(tp, 'DisplayName', 'True Aircraft', 'Marker', 'd');
detPlotter  = detectionPlotter(tp, 'DisplayName', 'Radar Detections', 'Marker', 's');
trkPlotter  = trackPlotter(tp, 'DisplayName', 'Confirmed Tracks', 'Marker', 'o');
view(tp.Parent, 90, 90); % Top-down view: North (+X) Up, East (+Y) Right

%% 4. Simulation Loop
confirmedTracks = objectTrack.empty;
while advance(scene) && isvalid(tp.Parent)
    simTime = scene.SimulationTime;
    targets = targetPoses(radarPlat);

    % Generate 3D radar detections (real targets + false alarms)
    dets = radar(targets, simTime);

    % =====================================================================
    % [EW & ECCM HOOK] - Drop jamming, deception, and ECCM code right here
    % =====================================================================

    if isLocked(tracker) || ~isempty(dets)
        confirmedTracks = tracker(dets, simTime);
    else
        confirmedTracks = objectTrack.empty;
    end

    % Update built-in display
    plotCoverage(covPlotter, coverageConfig(radar));
    plotPlatform(platPlotter, [tgt1.Position; tgt2.Position]);

    if ~isempty(dets)
        detPos = cellfun(@(d) d.Measurement(1:3)', dets, 'UniformOutput', false);
        plotDetection(detPlotter, vertcat(detPos{:}));
    else
        plotDetection(detPlotter, zeros(0, 3));
    end

    if ~isempty(confirmedTracks)
        [trkPos, trkCov] = getTrackPositions(confirmedTracks, [1 0 0 0 0 0; 0 0 1 0 0 0; 0 0 0 0 1 0]);
        labels = arrayfun(@(t) sprintf('TRK %d', t.TrackID), confirmedTracks(:), 'UniformOutput', false);
        plotTrack(trkPlotter, trkPos, trkCov, labels);
    else
        plotTrack(trkPlotter, zeros(0, 3));
    end
    drawnow limitrate;
end