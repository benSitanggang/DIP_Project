%% AESA Radar Simulation - DRFM Deception & Barrage Noise Jamming (No ECCM)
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

%% 2. Electronic Warfare (EW) Mode
% Options: "None" | "RGPO" | "FalseTargets" | "NoiseJamming"
ewMode = "None";

% Noise Jamming Parameters (Target 2 = Self-Screening / Escort Jammer)
selfBurnThroughRange = 5700; % m: range where Target 2 burns through its own noise
beamwidthAz          = 6;    % deg: matches radar azimuth FieldOfView(1)
sidelobeFloor        = 10^(-25/10); % -25 dB AESA sidelobe level

%% 3. Built-In Electronically Scanned AESA Radar & GNN Tracker
radar = radarDataGenerator(1, ...
    'ScanMode', 'Electronic', ...
    'FieldOfView', [beamwidthAz; 60], ...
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
    'AssignmentThreshold', 160, ...
    'ConfirmationThreshold', [2 35], ...
    'DeletionThreshold', [45 45]);

%% 4. Built-In Tactical Display (theaterPlot)
tp          = theaterPlot('XLimits', [-1000 11000], 'YLimits', [-6000 6000], 'ZLimits', [-4000 500]);
covPlotter  = coveragePlotter(tp, 'DisplayName', 'AESA Beam', 'Color', 'g');
platPlotter = platformPlotter(tp, 'DisplayName', 'True Aircraft', 'Marker', 'd');
detPlotter  = detectionPlotter(tp, 'DisplayName', 'Radar Detections', 'Marker', 's');
jamPlotter  = detectionPlotter(tp, 'DisplayName', 'EW Strobe / Decoy', ...
    'Marker', '^', 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'r');
trkPlotter  = trackPlotter(tp, 'DisplayName', 'Confirmed Tracks', 'Marker', 'o');
view(tp.Parent, 90, 90); % Top-down view: North (+X) Up, East (+Y) Right

%% 5. Simulation Loop
confirmedTracks = objectTrack.empty;
lastEwViz       = zeros(0, 3); % Keeps decoy/strobe markers visible between sweeps

while advance(scene) && isvalid(tp.Parent)
    simTime = scene.SimulationTime;
    targets = targetPoses(radarPlat);

    % Generate 3D radar detections (real targets + false alarms)
    dets = radar(targets, simTime);

    % =====================================================================
    % [EW MODULE] - Jamming / Deception on Target 2 (Starts at t = 6 s)
    % =====================================================================
    pullDist  = 0;
    rgpoPhase = "STANDBY";
    jamStatus = "STANDBY";
    jamRange  = norm(tgt2.Position);

    if ewMode ~= "None" && simTime >= 6
        jamPos = tgt2.Position(:); % 3x1 NED position of jammer aircraft
        jamAz  = atan2d(jamPos(2), jamPos(1));

        % Check if the scanning AESA beam illuminated Target 2 on this dwell
        idxTgt2 = 0;
        for k = 1:numel(dets)
            if norm(dets{k}.Measurement(1:3) - jamPos) < 150
                idxTgt2 = k;
                break;
            end
        end

        if ewMode == "RGPO"
            cycleTime = mod(simTime - 6, 18); % 2 s hook + 12 s walk-off + 4 s dump

            if cycleTime < 2
                % Phase 1: HOOK (hold at 0 m to capture the radar's range gate)
                rgpoPhase = "HOOK";
                pullDist  = 0;
                if idxTgt2 > 0
                    lastEwViz = jamPos.';
                end

            elseif cycleTime < 14
                % Phase 2: WALK-OFF (gentler 16 m/s^2 ramp to +1,152 m so CV filter stays locked)
                rgpoPhase = "WALK-OFF";
                dt        = cycleTime - 2;
                pullDist  = 8 * dt^2;
                if idxTgt2 > 0
                    uLos                 = jamPos / norm(jamPos);
                    spoofPos             = jamPos + pullDist * uLos;
                    spoofDet             = dets{idxTgt2};
                    spoofDet.Measurement = spoofPos;
                    dets{idxTgt2}        = spoofDet; % High-power repeater captures range gate
                    lastEwViz            = spoofPos.';
                end

            else
                % Phase 3: DUMP (4 s off so hijacked track dies & radar re-confirms Target 2)
                rgpoPhase = "DUMP";
                pullDist  = 0;
                lastEwViz = zeros(0, 3);
            end

        elseif ewMode == "FalseTargets"
            if idxTgt2 > 0
                % Two ghost wingmen flying in formation with Target 2 (NED meters)
                offsets   = [ 600 -1000 0; ...
                             -500  1100 0];
                lastEwViz = zeros(size(offsets, 1), 3);

                for g = 1:size(offsets, 1)
                    spoofPos             = jamPos + offsets(g, :).';
                    spoofDet             = dets{idxTgt2};
                    spoofDet.Measurement = spoofPos;
                    dets{end+1}          = spoofDet; %#ok<SAGROW>
                    lastEwViz(g, :)      = spoofPos.';
                end
            end

        elseif ewMode == "NoiseJamming"
            % 1. Visualize angle-only noise strobe along Target 2's bearing
            strobeR   = (1000:600:10600).';
            lastEwViz = [strobeR * cosd(jamAz), strobeR * sind(jamAz), ...
                         repmat(jamPos(3), numel(strobeR), 1)];

            % 2. Suppress detections where Jamming-to-Signal exceeds burn-through
            keep = true(size(dets));
            for k = 1:numel(dets)
                mPos   = dets{k}.Measurement(1:3);
                detR   = norm(mPos);
                detAz  = atan2d(mPos(2), mPos(1));
                azDiff = mod(detAz - jamAz + 180, 360) - 180;

                % One-way antenna gain toward jammer (Gaussian mainlobe + sidelobe floor)
                gJam = max(exp(-2.7726 * (azDiff / beamwidthAz)^2), sidelobeFloor);

                % S/J margin relative to burn-through threshold (1.0 = 0 dB burn-through)
                sjMargin = (selfBurnThroughRange^2 * jamRange^2) / (gJam * detR^4);

                if sjMargin < 1.0
                    keep(k) = false; % Raised CFAR noise floor masks the detection
                end
            end
            dets = dets(keep);

            if jamRange > selfBurnThroughRange
                jamStatus = "JAMMING (MASKED)";
            else
                jamStatus = "BURN-THROUGH";
            end
        end
    else
        lastEwViz = zeros(0, 3);
    end

    % =====================================================================
    % [ECCM HOOK] - Implement your chosen ECCM technique here later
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

    plotDetection(jamPlotter, lastEwViz);

    if ~isempty(confirmedTracks)
        [trkPos, trkCov] = getTrackPositions(confirmedTracks, [1 0 0 0 0 0; 0 0 1 0 0 0; 0 0 0 0 1 0]);
        labels = arrayfun(@(t) sprintf('TRK %d', t.TrackID), confirmedTracks(:), 'UniformOutput', false);
        plotTrack(trkPlotter, trkPos, trkCov, labels);
    else
        plotTrack(trkPlotter, zeros(0, 3));
    end

    if ewMode == "RGPO"
        title(tp.Parent, sprintf('t = %.1f s  |  RGPO [%s]  Pull-Off: +%.0f m  |  Tracks: %d', ...
            simTime, rgpoPhase, pullDist, numel(confirmedTracks)));
    elseif ewMode == "NoiseJamming"
        title(tp.Parent, sprintf('t = %.1f s  |  Noise [%s]  R_j: %.1f / BT: %.1f km  |  Tracks: %d', ...
            simTime, jamStatus, jamRange/1000, selfBurnThroughRange/1000, numel(confirmedTracks)));
    else
        title(tp.Parent, sprintf('t = %.1f s  |  Mode: %s  |  Tracks: %d', ...
            simTime, ewMode, numel(confirmedTracks)));
    end
    drawnow limitrate;
end