%% AESA Radar Simulation - DRFM Deception, Noise Jamming & Waveform Diversity ECCM
clear; clc; close all;

%% 1. Scenario & Two Air Targets (NED: X = North, Y = East, Z = Down) [ORIGINAL]
dwellRate = 40; % 40 Hz (25 ms per dwell) [ORIGINAL]
scene     = trackingScenario('UpdateRate', dwellRate, 'StopTime', 40); % [ORIGINAL]

radarPlat = platform(scene); % Stationary ground radar at [0, 0, 0] [ORIGINAL]

% Both aircraft stay inside +/-30 deg azimuth and +12 to +28 deg elevation [ORIGINAL]
tgt1 = platform(scene); % [ORIGINAL]
tgt1.Trajectory = waypointTrajectory([8500 -3200 -2000; 4500 2200 -2000], [0 40]); % [ORIGINAL]

tgt2 = platform(scene); % [ORIGINAL]
tgt2.Trajectory = waypointTrajectory([7200 2800 -2500; 4200 -2200 -2500], [0 40]); % [ORIGINAL]

%% 2. Electronic Warfare (EW) & ECCM Configuration
% --- [ORIGINAL] EW Parameters ---
% Options: "None" | "RGPO" | "FalseTargets" | "NoiseJamming" [ORIGINAL]
ewMode = "NoiseJamming"; % Set to desired mode ("None", "RGPO", "FalseTargets", "NoiseJamming") [ORIGINAL]

% Noise Jamming Parameters (Target 2 = Self-Screening / Escort Jammer) [ORIGINAL]
selfBurnThroughRange = 5700; % m: range where Target 2 burns through its own noise [ORIGINAL]
beamwidthAz          = 6;    % deg: matches radar azimuth FieldOfView(1) [ORIGINAL]
sidelobeFloor        = 10^(-25/10); % -25 dB AESA sidelobe level [ORIGINAL]

% --- [NEW - ECCM] Waveform Diversity Parameters ---
eccmEnabled      = true;  % [NEW - ECCM] Toggle waveform diversity ECCM on/off
numWaveforms     = 8;     % [NEW - ECCM] Size of orthogonal waveform library
crossCorrGain_dB = 25;    % [NEW - ECCM] Matched-filter rejection for mismatched waveforms (dB)
chirpCouplingSec = 0.08;  % [NEW - ECCM] Range-Doppler coupling constant (s) for up/down LFM chirps
chirpGateThresh  = 35;    % [NEW - ECCM] Max allowed range jump across alternating chirps (m)
isSpotJammer     = false; % [NEW - ECCM] false = Barrage Noise (ECCM ineffective); true = Spot Noise

dwellCount       = 0;           % [NEW - ECCM] Tracks current dwell index for waveform hopping
prevTargetObs    = zeros(0, 5); % [NEW - ECCM] History buffer: [simTime, range, az, chirpSign, usedFlag]

%% 3. Built-In Electronically Scanned AESA Radar & GNN Tracker [ORIGINAL]
radar = radarDataGenerator(1, ... % [ORIGINAL]
    'ScanMode', 'Electronic', ...
    'FieldOfView', [beamwidthAz; 60], ...
    'UpdateRate', dwellRate, ...
    'ReferenceRange', 15000, ...
    'ReferenceRCS', 10, ...
    'FalseAlarmRate', 1e-6, ...
    'HasElevation', true, ...
    'DetectionCoordinates', 'Body');

% Thresholds in dwell steps (40 Hz, max allowed value = 50): [ORIGINAL]
% Confirm on 2 hits within 35 dwells (0.875 s); delete after 45 missed dwells (1.125 s) [ORIGINAL]
tracker = trackerGNN( ... % [ORIGINAL]
    'FilterInitializationFcn', @initcvekf, ...
    'AssignmentThreshold', 160, ...
    'ConfirmationThreshold', [2 35], ...
    'DeletionThreshold', [45 45]);

%% 4. Built-In Tactical Display (theaterPlot) [ORIGINAL]
tp          = theaterPlot('XLimits', [-1000 11000], 'YLimits', [-6000 6000], 'ZLimits', [-4000 500]); % [ORIGINAL]
covPlotter  = coveragePlotter(tp, 'DisplayName', 'AESA Beam', 'Color', 'g'); % [ORIGINAL]
platPlotter = platformPlotter(tp, 'DisplayName', 'True Aircraft', 'Marker', 'd'); % [ORIGINAL]
detPlotter  = detectionPlotter(tp, 'DisplayName', 'Radar Detections', 'Marker', 's'); % [ORIGINAL]
jamPlotter  = detectionPlotter(tp, 'DisplayName', 'EW Strobe / Decoy', ... % [ORIGINAL]
    'Marker', '^', 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'r');
trkPlotter  = trackPlotter(tp, 'DisplayName', 'Confirmed Tracks', 'Marker', 'o'); % [ORIGINAL]
view(tp.Parent, 90, 90); % Top-down view: North (+X) Up, East (+Y) Right [ORIGINAL]

%% 5. Simulation Loop
confirmedTracks = objectTrack.empty; % [ORIGINAL]
lastEwViz       = zeros(0, 3);       % Keeps decoy/strobe markers visible between sweeps [ORIGINAL]

% --- [NEW - METRICS] Performance History Logger ---
history = struct('time', [], 'snr1_dB', [], 'snr2_dB', [], 'sj2_dB', [], ... % [NEW - METRICS]
                 'rmse1', [], 'rmse2', [], 'falseTracks', [], 'rejectedDets', []); % [NEW - METRICS]

while advance(scene) && isvalid(tp.Parent) % [ORIGINAL]
    simTime = scene.SimulationTime; % [ORIGINAL]
    targets = targetPoses(radarPlat); % [ORIGINAL]

    % Generate 3D radar detections (real targets + false alarms) [ORIGINAL]
    dets = radar(targets, simTime); % [ORIGINAL]

    % --- [NEW - ECCM] Select Active Dwell Waveform & Chirp Polarity ---
    dwellCount = dwellCount + 1;                             % [NEW - ECCM]
    activeWfID = mod(dwellCount - 1, numWaveforms) + 1;      % [NEW - ECCM] Hop orthogonal waveform ID
    chirpSign  = (-1)^dwellCount;                            % [NEW - ECCM] Alternate +1 (up) / -1 (down) chirp
    detMeta    = repmat([activeWfID, 12.0, 0.0], numel(dets), 1); % [NEW - ECCM] [wfID, snrMargin_dB, chirpBias_m]

    % =====================================================================
    % [EW MODULE] - Jamming / Deception on Target 2 (Starts at t = 6 s)
    % =====================================================================
    pullDist  = 0;         % [ORIGINAL]
    rgpoPhase = "STANDBY"; % [ORIGINAL]
    jamStatus = "STANDBY"; % [ORIGINAL]
    jamRange  = norm(tgt2.Position); % [ORIGINAL]

    if ewMode ~= "None" && simTime >= 6 % [ORIGINAL]
        jamPos = tgt2.Position(:); % 3x1 NED position of jammer aircraft [ORIGINAL]
        jamAz  = atan2d(jamPos(2), jamPos(1)); % [ORIGINAL]

        % Check if the scanning AESA beam illuminated Target 2 on this dwell [ORIGINAL]
        idxTgt2 = 0; % [ORIGINAL]
        for k = 1:numel(dets) % [ORIGINAL]
            if norm(dets{k}.Measurement(1:3) - jamPos) < 150 % [ORIGINAL]
                idxTgt2 = k; % [ORIGINAL]
                break; % [ORIGINAL]
            end
        end

        if ewMode == "RGPO" % [ORIGINAL]
            cycleTime = mod(simTime - 6, 18); % 2 s hook + 12 s walk-off + 4 s dump [ORIGINAL]

            if cycleTime < 2 % [ORIGINAL]
                % Phase 1: HOOK (hold at 0 m to capture the radar's range gate) [ORIGINAL]
                rgpoPhase = "HOOK"; % [ORIGINAL]
                pullDist  = 0; % [ORIGINAL]
                if idxTgt2 > 0 % [ORIGINAL]
                    lastEwViz = jamPos.'; % [ORIGINAL]
                end

            elseif cycleTime < 14 % [ORIGINAL]
                % Phase 2: WALK-OFF (gentler 16 m/s^2 ramp to +1,152 m so CV filter stays locked) [ORIGINAL]
                rgpoPhase = "WALK-OFF"; % [ORIGINAL]
                dt        = cycleTime - 2; % [ORIGINAL]
                pullDist  = 8 * dt^2; % [ORIGINAL]
                pullRate  = 16 * dt; % [NEW - ECCM] Instantaneous walk-off velocity (m/s)

                if idxTgt2 > 0 % [ORIGINAL]
                    uLos = jamPos / norm(jamPos); % [ORIGINAL]

                    % [NEW - ECCM] Uncompensated delay repeater induces opposite range-Doppler
                    % coupling bias on up-chirps (+1) vs. down-chirps (-1)
                    chirpBias = eccmEnabled * (chirpSign * chirpCouplingSec * pullRate); % [NEW - ECCM]

                    spoofPos             = jamPos + (pullDist + chirpBias) * uLos; % [MODIFIED FOR ECCM]
                    spoofDet             = dets{idxTgt2}; % [ORIGINAL]
                    spoofDet.Measurement = spoofPos; % [ORIGINAL]
                    dets{idxTgt2}        = spoofDet; % High-power repeater captures range gate [ORIGINAL]
                    detMeta(idxTgt2, :)  = [activeWfID, 15.0, chirpBias]; % [NEW - ECCM]
                    lastEwViz            = spoofPos.'; % [ORIGINAL]
                end

            else % [ORIGINAL]
                % Phase 3: DUMP (4 s off so hijacked track dies & radar re-confirms Target 2) [ORIGINAL]
                rgpoPhase = "DUMP"; % [ORIGINAL]
                pullDist  = 0; % [ORIGINAL]
                lastEwViz = zeros(0, 3); % [ORIGINAL]
            end

        elseif ewMode == "FalseTargets" % [ORIGINAL]
            if idxTgt2 > 0 % [ORIGINAL]
                % Two ghost wingmen flying in formation with Target 2 (NED meters) [ORIGINAL]
                offsets   = [ 600 -1000 0; ... % [ORIGINAL]
                             -500  1100 0];
                lastEwViz = zeros(size(offsets, 1), 3); % [ORIGINAL]

                for g = 1:size(offsets, 1) % [ORIGINAL]
                    spoofPos             = jamPos + offsets(g, :).'; % [ORIGINAL]
                    spoofDet             = dets{idxTgt2}; % [ORIGINAL]
                    spoofDet.Measurement = spoofPos; % [ORIGINAL]
                    dets{end+1}          = spoofDet; %#ok<SAGROW> [ORIGINAL]
                    lastEwViz(g, :)      = spoofPos.'; % [ORIGINAL]

                    % [NEW - ECCM] Ghosts closer in range than Target 2 must replay a prior
                    % dwell's waveform -> mismatched wfID when waveform diversity is active
                    isPrePulseReplay = norm(spoofPos) < jamRange; % [NEW - ECCM]
                    if eccmEnabled && isPrePulseReplay % [NEW - ECCM]
                        replayWfID = mod(activeWfID - 2, numWaveforms) + 1; % [NEW - ECCM]
                        snrMargin  = 14.0 - crossCorrGain_dB; % [NEW - ECCM] Fails CFAR threshold
                    else % [NEW - ECCM]
                        replayWfID = activeWfID; % [NEW - ECCM]
                        snrMargin  = 14.0;       % [NEW - ECCM]
                    end
                    detMeta(end+1, :) = [replayWfID, snrMargin, 0.0]; %#ok<SAGROW> [NEW - ECCM]
                end
            end

        elseif ewMode == "NoiseJamming" % [ORIGINAL]
            % 1. Visualize angle-only noise strobe along Target 2's bearing [ORIGINAL]
            strobeR   = (1000:600:10600).'; % [ORIGINAL]
            lastEwViz = [strobeR * cosd(jamAz), strobeR * sind(jamAz), ... % [ORIGINAL]
                         repmat(jamPos(3), numel(strobeR), 1)];

            % [NEW - ECCM] Frequency agility dilutes narrowband spot jamming, NOT barrage noise
            agilityFactor = 1.0; % [NEW - ECCM]
            if eccmEnabled && isSpotJammer % [NEW - ECCM]
                agilityFactor = numWaveforms; % [NEW - ECCM]
            end

            % 2. Suppress detections where Jamming-to-Signal exceeds burn-through [ORIGINAL]
            keep = true(size(dets)); % [ORIGINAL]
            for k = 1:numel(dets) % [ORIGINAL]
                mPos   = dets{k}.Measurement(1:3); % [ORIGINAL]
                detR   = norm(mPos); % [ORIGINAL]
                detAz  = atan2d(mPos(2), mPos(1)); % [ORIGINAL]
                azDiff = mod(detAz - jamAz + 180, 360) - 180; % [ORIGINAL]

                % One-way antenna gain toward jammer (Gaussian mainlobe + sidelobe floor) [ORIGINAL]
                gJam = max(exp(-2.7726 * (azDiff / beamwidthAz)^2), sidelobeFloor); % [ORIGINAL]

                % S/J margin relative to burn-through threshold (1.0 = 0 dB burn-through) [MODIFIED FOR ECCM]
                sjMargin = agilityFactor * (selfBurnThroughRange^2 * jamRange^2) / (gJam * detR^4);

                if sjMargin < 1.0 % [ORIGINAL]
                    keep(k) = false; % Raised CFAR noise floor masks the detection [ORIGINAL]
                end
            end
            dets    = dets(keep); % [ORIGINAL]
            detMeta = detMeta(keep, :); % [NEW - ECCM] Keep metadata aligned with surviving detections

            if (jamRange / sqrt(agilityFactor)) > selfBurnThroughRange % [MODIFIED FOR ECCM]
                jamStatus = "JAMMING (MASKED)"; % [ORIGINAL]
            else % [ORIGINAL]
                jamStatus = "BURN-THROUGH"; % [ORIGINAL]
            end
        end
    else % [ORIGINAL]
        lastEwViz = zeros(0, 3); % [ORIGINAL]
    end

    % =====================================================================
    % [ECCM HOOK] - Waveform Correlation & Chirp-Polarity Consistency Gate [NEW - ECCM]
    % =====================================================================
    rejectedCount = 0; % [NEW - ECCM]
    if eccmEnabled && ~isempty(dets) % [NEW - ECCM]
        validMask    = true(size(dets));      % [NEW - ECCM]
        newTargetObs = zeros(numel(dets), 5); % [NEW - ECCM]

        for k = 1:numel(dets) % [NEW - ECCM]
            mPos      = dets{k}.Measurement(1:3); % [NEW - ECCM]
            detR      = norm(mPos);               % [NEW - ECCM]
            detAz     = atan2d(mPos(2), mPos(1)); % [NEW - ECCM]
            wfID      = detMeta(k, 1);            % [NEW - ECCM]
            snrMargin = detMeta(k, 2);            % [NEW - ECCM]

            % Stage 1: Orthogonal Waveform Matched-Filter Check [NEW - ECCM]
            if wfID ~= activeWfID || snrMargin < 0 % [NEW - ECCM]
                validMask(k)  = false; % [NEW - ECCM]
                rejectedCount = rejectedCount + 1; % [NEW - ECCM]
                continue; % [NEW - ECCM]
            end

            % Stage 2: Alternating Up/Down Chirp Range-Consistency Check (against RGPO) [NEW - ECCM]
            if ~isempty(prevTargetObs) % [NEW - ECCM]
                dtObs      = simTime - prevTargetObs(:, 1); % [NEW - ECCM]
                azMatch    = abs(mod(detAz - prevTargetObs(:, 3) + 180, 360) - 180) < 2.5; % [NEW - ECCM]
                candidates = find(dtObs > 0 & dtObs < 0.5 & azMatch); % [NEW - ECCM]

                if ~isempty(candidates) % [NEW - ECCM]
                    [~, bestIdx] = min(abs(detR - prevTargetObs(candidates, 2))); % [NEW - ECCM]
                    prevIdx      = candidates(bestIdx); % [NEW - ECCM]
                    prevR        = prevTargetObs(prevIdx, 2); % [NEW - ECCM]
                    prevSign     = prevTargetObs(prevIdx, 4); % [NEW - ECCM]

                    % Reject abrupt range-coupling reversals between opposite chirp slopes [NEW - ECCM]
                    if prevSign ~= chirpSign && abs(detR - prevR) > chirpGateThresh % [NEW - ECCM]
                        validMask(k)  = false; % [NEW - ECCM]
                        rejectedCount = rejectedCount + 1; % [NEW - ECCM]
                    end
                end
            end

            newTargetObs(k, :) = [simTime, detR, detAz, chirpSign, 0]; % [NEW - ECCM]
        end

        dets          = dets(validMask); % [NEW - ECCM]
        prevTargetObs = newTargetObs(validMask, :); % [NEW - ECCM]
    end

    % --- [ORIGINAL] Update GNN Tracker ---
    if isLocked(tracker) || ~isempty(dets) % [ORIGINAL]
        confirmedTracks = tracker(dets, simTime); % [ORIGINAL]
    else % [ORIGINAL]
        confirmedTracks = objectTrack.empty; % [ORIGINAL]
    end

    % --- [NEW - METRICS] Compute & Record Dwell Performance Metrics ---
    r1      = norm(tgt1.Position); % [NEW - METRICS]
    r2      = norm(tgt2.Position); % [NEW - METRICS]
    snr1_dB = 13.2 + 40 * log10(15000 / r1); % [NEW - METRICS] Analytical SNR from ReferenceRange
    snr2_dB = 13.2 + 40 * log10(15000 / r2); % [NEW - METRICS]

    if ewMode == "NoiseJamming" && simTime >= 6 % [NEW - METRICS]
        effAgility = 1.0 + eccmEnabled * isSpotJammer * (numWaveforms - 1); % [NEW - METRICS]
        sj2_dB     = 10 * log10(effAgility * (selfBurnThroughRange^2) / (r2^2)); % [NEW - METRICS]
    else % [NEW - METRICS]
        sj2_dB = Inf; % [NEW - METRICS]
    end

    err1 = NaN; err2 = NaN; falseTrkCount = 0; % [NEW - METRICS]
    if ~isempty(confirmedTracks) % [NEW - METRICS]
        [trkPosTmp, ~] = getTrackPositions(confirmedTracks, [1 0 0 0 0 0; 0 0 1 0 0 0; 0 0 0 0 1 0]); % [NEW - METRICS]
        for i = 1:size(trkPosTmp, 1) % [NEW - METRICS]
            d1 = norm(trkPosTmp(i, :) - tgt1.Position); % [NEW - METRICS]
            d2 = norm(trkPosTmp(i, :) - tgt2.Position); % [NEW - METRICS]
            if d1 < 250 && (isnan(err1) || d1 < err1) % [NEW - METRICS]
                err1 = d1; % [NEW - METRICS]
            elseif d2 < 250 && (isnan(err2) || d2 < err2) % [NEW - METRICS]
                err2 = d2; % [NEW - METRICS]
            else % [NEW - METRICS]
                falseTrkCount = falseTrkCount + 1; % [NEW - METRICS]
            end
        end
    end

    history.time(end+1)         = simTime;       % [NEW - METRICS]
    history.snr1_dB(end+1)      = snr1_dB;       % [NEW - METRICS]
    history.snr2_dB(end+1)      = snr2_dB;       % [NEW - METRICS]
    history.sj2_dB(end+1)       = sj2_dB;        % [NEW - METRICS]
    history.rmse1(end+1)        = err1;          % [NEW - METRICS]
    history.rmse2(end+1)        = err2;          % [NEW - METRICS]
    history.falseTracks(end+1)  = falseTrkCount; % [NEW - METRICS]
    history.rejectedDets(end+1) = rejectedCount; % [NEW - METRICS]

    % --- [ORIGINAL + FIX] Update Built-In Tactical Display ---
    if isvalid(tp.Parent) % [FIX] Guard against closing the figure mid-dwell
        plotCoverage(covPlotter, coverageConfig(radar)); % [ORIGINAL]
        plotPlatform(platPlotter, [tgt1.Position; tgt2.Position]); % [ORIGINAL]

        if ~isempty(dets) % [ORIGINAL]
            detPos = cellfun(@(d) d.Measurement(1:3)', dets, 'UniformOutput', false); % [ORIGINAL]
            plotDetection(detPlotter, vertcat(detPos{:})); % [ORIGINAL]
        else % [ORIGINAL]
            plotDetection(detPlotter, zeros(0, 3)); % [ORIGINAL]
        end

        plotDetection(jamPlotter, lastEwViz); % [ORIGINAL]

        if ~isempty(confirmedTracks) % [ORIGINAL]
            [trkPos, trkCov] = getTrackPositions(confirmedTracks, [1 0 0 0 0 0; 0 0 1 0 0 0; 0 0 0 0 1 0]); % [ORIGINAL]
            labels = arrayfun(@(t) sprintf('TRK %d', t.TrackID), confirmedTracks(:), 'UniformOutput', false); % [ORIGINAL]
            plotTrack(trkPlotter, trkPos, trkCov, labels); % [ORIGINAL]
        else % [ORIGINAL]
            plotTrack(trkPlotter, zeros(0, 3)); % [ORIGINAL]
        end

        if isvalid(tp.Parent) % [FIX] Re-verify before updating title
            if ewMode == "RGPO" % [ORIGINAL]
                title(tp.Parent, sprintf('t = %.1f s  |  RGPO [%s]  Pull-Off: +%.0f m  |  Tracks: %d', ... % [ORIGINAL]
                    simTime, rgpoPhase, pullDist, numel(confirmedTracks)));
            elseif ewMode == "NoiseJamming" % [ORIGINAL]
                title(tp.Parent, sprintf('t = %.1f s  |  Noise [%s]  R_j: %.1f / BT: %.1f km  |  Tracks: %d', ... % [ORIGINAL]
                    simTime, jamStatus, jamRange/1000, selfBurnThroughRange/1000, numel(confirmedTracks)));
            else % [ORIGINAL]
                title(tp.Parent, sprintf('t = %.1f s  |  Mode: %s  |  Tracks: %d', ... % [ORIGINAL]
                    simTime, ewMode, numel(confirmedTracks)));
            end
            drawnow limitrate; % [ORIGINAL]
        end
    else % [FIX]
        break; % [FIX] Exit cleanly to print Section 6 metrics if figure was closed
    end
end

%% 6. Post-Simulation Performance Readout [NEW - METRICS]
activeMask = history.time >= 6; % [NEW - METRICS] Evaluate active EW window (t >= 6 s)
fprintf('\n=== PERFORMANCE SUMMARY (Mode: %s | ECCM: %d) ===\n', ewMode, eccmEnabled); % [NEW - METRICS]
fprintf('Target 1 Continuity: %.1f%% | Mean Position Error: %.1f m\n', ... % [NEW - METRICS]
    100 * mean(~isnan(history.rmse1(activeMask))), mean(history.rmse1(activeMask), 'omitnan')); % [NEW - METRICS]
fprintf('Target 2 Continuity: %.1f%% | Mean Position Error: %.1f m\n', ... % [NEW - METRICS]
    100 * mean(~isnan(history.rmse2(activeMask))), mean(history.rmse2(activeMask), 'omitnan')); % [NEW - METRICS]
fprintf('Avg False Tracks/Dwell: %.2f | Total ECCM Rejections: %d\n', ... % [NEW - METRICS]
    mean(history.falseTracks(activeMask)), sum(history.rejectedDets(activeMask))); % [NEW - METRICS]
