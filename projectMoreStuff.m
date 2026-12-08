%% AESA Radar Simulation - DRFM Deception, Noise Jamming & Waveform Diversity ECCM
clear; clc; close all;
rng(42); % Lock random seed so identical configurations produce identical runs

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
ewMode = "RGPO"; % Set to desired mode ("None", "RGPO", "FalseTargets", "NoiseJamming")

% Noise Jamming Parameters (Target 2 = Self-Screening / Escort Jammer) [ORIGINAL]
selfBurnThroughRange = 5700; % m: range where Target 2 burns through its own noise [ORIGINAL]
beamwidthAz          = 6;    % deg: matches radar azimuth FieldOfView(1) [ORIGINAL]
sidelobeFloor        = 10^(-25/10); % -25 dB AESA sidelobe level [ORIGINAL]

% --- [NEW - IMAGING] Nominal Radar Resolution & Imaging Parameters ---
c_light          = 3e8;                  % Speed of light (m/s)
fc_nom           = 3e9;                  % Nominal S-band carrier (3 GHz -> lambda = 10 cm)
Bw               = 2.8e6;                % LFM chirp bandwidth (Hz) shared with Section 7 & 8
dR_m             = c_light / (2 * Bw);   % Derived range resolution (53.6 m)
enableImagingFig = true;                 % Set false to hide Section 8 imaging figure

% --- Waveform Diversity ECCM Parameters ---
eccmEnabled      = true;   % Toggle waveform diversity ECCM on/off
numWaveforms     = 8;      % Size of orthogonal waveform library
crossCorrGain_dB = 25;     % Matched-filter rejection for mismatched waveforms (dB)
chirpCouplingSec = 0.25;   % Range-Doppler coupling constant (s) for up/down LFM chirps
chirpGateThresh  = 25;     % Max velocity-compensated range jump on chirp flip (m)
isSpotJammer     = true;   % false = Barrage Noise (ECCM ineffective); true = Spot Noise

dwellCount       = 0;             % Tracks current dwell index for waveform hopping
tgt2Chirp        = 1;             % Tracks per-target AESA chirp alternation on Target 2
prevTargetObs    = zeros(0, 6);   % Rolling history: [simTime, range, az, chirpSign, rangeRate, hasVel]

%% 3. Built-In Electronically Scanned AESA Radar & GNN Tracker [ORIGINAL]
radar = radarDataGenerator(1, ... % [ORIGINAL]
    'ScanMode', 'Electronic', ...
    'FieldOfView', [beamwidthAz; 60], ...
    'RangeResolution', dR_m, ... % [NEW - IMAGING] Coupled to Bw = 2.8 MHz (53.6 m)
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

% --- [NEW - METRICS + IMAGING] Performance & Geometry History Logger ---
history = struct('time', [], 'r1', [], 'r2', [], 'az1', [], 'az2', [], 'pos2', zeros(0, 3), ...
                 'snr1_dB', [], 'snr2_dB', [], 'sj2_dB', [], ...
                 'rmse1', [], 'rmse2', [], 'falseTracks', [], 'rejectedDets', []);

while advance(scene) && isvalid(tp.Parent) % [ORIGINAL]
    simTime = scene.SimulationTime; % [ORIGINAL]
    targets = targetPoses(radarPlat); % [ORIGINAL]

    % Generate 3D radar detections (real targets + false alarms) [ORIGINAL]
    dets = radar(targets, simTime); % [ORIGINAL]

    % --- Select Active Dwell Waveform & Chirp Polarity ---
    dwellCount = dwellCount + 1;
    activeWfID = mod(dwellCount - 1, numWaveforms) + 1; % Hop orthogonal waveform ID
    chirpSign  = (-1)^dwellCount;                       % Alternate +1 (up) / -1 (down) chirp
    detMeta    = repmat([activeWfID, 12.0, 0.0, chirpSign], numel(dets), 1); % [wfID, snrMargin_dB, chirpBias_m, chirpSign]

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
                    tgt2Chirp           = -tgt2Chirp; % Alternate chirp on each Target 2 revisit
                    detMeta(idxTgt2, 4) = tgt2Chirp;
                    lastEwViz           = jamPos.'; % [ORIGINAL]
                end

            elseif cycleTime < 14 % [ORIGINAL]
                % Phase 2: WALK-OFF (gentler 16 m/s^2 ramp to +1,152 m so CV filter stays locked) [ORIGINAL]
                rgpoPhase = "WALK-OFF"; % [ORIGINAL]
                dt        = cycleTime - 2; % [ORIGINAL]
                pullDist  = 8 * dt^2; % [ORIGINAL]
                pullRate  = 16 * dt;  % Instantaneous walk-off velocity (m/s)

                if idxTgt2 > 0 % [ORIGINAL]
                    tgt2Chirp = -tgt2Chirp; % AESA scheduler alternates chirp on each revisit
                    uLos      = jamPos / norm(jamPos); % [ORIGINAL]

                    % Uncompensated delay repeater induces opposite range-Doppler
                    % coupling bias on up-chirps (+1) vs. down-chirps (-1)
                    chirpBias = eccmEnabled * (tgt2Chirp * chirpCouplingSec * pullRate);

                    spoofPos             = jamPos + (pullDist + chirpBias) * uLos; % [MODIFIED FOR ECCM]
                    spoofDet             = dets{idxTgt2}; % [ORIGINAL]
                    spoofDet.Measurement = spoofPos; % [ORIGINAL]

                    if eccmEnabled
                        % Leading-edge / multi-bin receiver retains skin echo alongside repeater
                        detMeta(idxTgt2, 4) = tgt2Chirp;
                        dets{end+1}         = spoofDet; %#ok<SAGROW>
                        detMeta(end+1, :)   = [activeWfID, 15.0, chirpBias, tgt2Chirp]; %#ok<SAGROW>
                    else
                        % Without ECCM, higher-power repeater captures the single range gate
                        dets{idxTgt2}       = spoofDet; % [ORIGINAL]
                        detMeta(idxTgt2, :) = [activeWfID, 15.0, chirpBias, tgt2Chirp];
                    end
                    lastEwViz = spoofPos.'; % [ORIGINAL]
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

                    % Ghosts closer in range than Target 2 must replay a prior
                    % dwell's waveform -> mismatched wfID when waveform diversity is active
                    isPrePulseReplay = norm(spoofPos) < jamRange;
                    if eccmEnabled && isPrePulseReplay
                        replayWfID = mod(activeWfID - 2, numWaveforms) + 1;
                        snrMargin  = 14.0 - crossCorrGain_dB; % Fails CFAR threshold
                    else
                        replayWfID = activeWfID;
                        snrMargin  = 14.0;
                    end
                    detMeta(end+1, :) = [replayWfID, snrMargin, 0.0, chirpSign]; %#ok<SAGROW>
                end
            end

        elseif ewMode == "NoiseJamming" % [ORIGINAL]
            % 1. Visualize angle-only noise strobe along Target 2's bearing [ORIGINAL]
            strobeR   = (1000:600:10600).'; % [ORIGINAL]
            lastEwViz = [strobeR * cosd(jamAz), strobeR * sind(jamAz), ... % [ORIGINAL]
                         repmat(jamPos(3), numel(strobeR), 1)];

            % Frequency agility dilutes narrowband spot jamming, NOT barrage noise
            agilityFactor = 1.0;
            if eccmEnabled && isSpotJammer
                agilityFactor = numWaveforms;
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
            detMeta = detMeta(keep, :); % Keep metadata aligned with surviving detections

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
    % [ECCM HOOK] - Waveform Correlation & Chirp-Polarity Consistency Gate
    % =====================================================================
    rejectedCount = 0;
    if eccmEnabled && ~isempty(dets)
        validMask        = true(size(dets));
        newTargetObs     = zeros(numel(dets), 6);
        validMatchedPrev = false(size(prevTargetObs, 1), 1);
        rejectedPrev     = false(size(prevTargetObs, 1), 1);

        for k = 1:numel(dets)
            mPos      = dets{k}.Measurement(1:3);
            detR      = norm(mPos);
            detAz     = atan2d(mPos(2), mPos(1));
            wfID      = detMeta(k, 1);
            snrMargin = detMeta(k, 2);
            detChirp  = detMeta(k, 4);

            % Stage 1: Orthogonal Waveform Matched-Filter Check
            if wfID ~= activeWfID || snrMargin < 0
                validMask(k)  = false;
                rejectedCount = rejectedCount + 1;
                continue;
            end

            % Stage 2: Velocity-Compensated Up/Down Chirp Consistency Check (against RGPO)
            estVel = 0;
            hasVel = 0;
            if ~isempty(prevTargetObs)
                dtObs      = simTime - prevTargetObs(:, 1);
                azMatch    = abs(mod(detAz - prevTargetObs(:, 3) + 180, 360) - 180) < 3.0;
                candidates = find(dtObs > 0.05 & dtObs < 1.5 & azMatch);

                if ~isempty(candidates)
                    prevR    = prevTargetObs(candidates, 2);
                    prevSign = prevTargetObs(candidates, 4);
                    prevVel  = prevTargetObs(candidates, 5);
                    prevHasV = prevTargetObs(candidates, 6);
                    dtCand   = dtObs(candidates);

                    % Predict expected range from prior radial velocity
                    rPred = prevR + prevHasV .* prevVel .* dtCand;
                    [minErr, bestIdx] = min(abs(detR - rPred));
                    prevIdx = candidates(bestIdx);

                    % Reject abrupt range-coupling reversals between opposite chirp slopes
                    if prevHasV(bestIdx) && prevSign(bestIdx) ~= detChirp && minErr > chirpGateThresh
                        validMask(k)          = false;
                        rejectedCount         = rejectedCount + 1;
                        rejectedPrev(prevIdx) = true;
                        continue;
                    end

                    estVel                    = (detR - prevR(bestIdx)) / dtCand(bestIdx);
                    hasVel                    = 1;
                    validMatchedPrev(prevIdx) = true;
                end
            end

            newTargetObs(k, :) = [simTime, detR, detAz, detChirp, estVel, hasVel];
        end

        dets = dets(validMask);

        % Keep unmatched targets' history intact; purge replaced, rejected-only, and stale (>1.5 s) rows
        if ~isempty(prevTargetObs)
            dropPrev      = validMatchedPrev | (rejectedPrev & ~validMatchedPrev);
            keepPrev      = ~dropPrev & ((simTime - prevTargetObs(:, 1)) < 1.5);
            prevTargetObs = prevTargetObs(keepPrev, :);
        end
        prevTargetObs = [prevTargetObs; newTargetObs(validMask, :)];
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
        sj2_dB = NaN; % [NEW - METRICS] Undefined (no noise jammer active)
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
    history.r1(end+1)           = r1;            % [NEW - IMAGING]
    history.r2(end+1)           = r2;            % [NEW - METRICS]
    history.az1(end+1)          = atan2d(tgt1.Position(2), tgt1.Position(1)); % [NEW - IMAGING]
    history.az2(end+1)          = atan2d(tgt2.Position(2), tgt2.Position(1)); % [NEW - IMAGING]
    history.pos2(end+1, :)      = tgt2.Position; % [NEW - IMAGING]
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
fprintf('Target 2 SNR Range: %.1f dB -> %.1f dB\n', history.snr2_dB(1), history.snr2_dB(end)); % [NEW - METRICS]

%% 7. Pulse Waveform Distortion & SNR/SJNR Analysis Figure [UPDATED - ADAPTIVE CFAR & DARK MODE]
if ~isempty(history.time)
    rng(42); % Reproducible thermal/jamming noise realization for clean comparison

    % Pick representative active-EW snapshot (t = 16.5 s, or last recorded time if closed early)
    snapTarget = min(16.5, history.time(end));
    [~, snapIdx] = min(abs(history.time - snapTarget));
    tSnap    = history.time(snapIdx);
    r2Snap   = history.r2(snapIdx);
    snr2Snap = history.snr2_dB(snapIdx);
    sj2Snap  = history.sj2_dB(snapIdx);

    % --- Synthesize Baseband/IF LFM Radar Pulse (10 us pulse, Bw from Section 2) ---
    fs      = 20e6;   % 20 MHz sampling rate (5.5x Nyquist)
    Tp      = 10e-6;  % 10 us pulse duration
    f0      = 0.8e6;  % Starting frequency for visualization (sweeps 0.8 <-> 3.6 MHz)
    Twin    = 75e-6;  % 75 us receive window (covers up to 11.25 km slant range)
    t       = (0 : 1/fs : Twin - 1/fs);
    t_us    = t * 1e6;
    Np      = round(Tp * fs);
    inPulse = (t >= 0) & (t < Tp);

    % Active chirp polarity at snapshot (+1 = up-chirp, -1 = down-chirp when ECCM is on)
    chirpDirSnap = 1;
    if eccmEnabled
        chirpDirSnap = (-1)^snapIdx;
    end

    % Helper to generate a delayed LFM chirp echo
    makeEcho = @(td, amp, cSign) amp * ((t >= td) & (t < td + Tp)) .* ...
        exp(1j * 2 * pi * ((f0 + (cSign < 0)*Bw) * max(0, t - td) + ...
        0.5 * (cSign * Bw / Tp) * max(0, t - td).^2));

    % Original transmitted pulse (Tx)
    s_tx = makeEcho(0, 1.0, chirpDirSnap);

    % Calibrate signal & thermal noise amplitudes so post-compression SNR matches snr2Snap
    sigma_n = 1.0; % Thermal noise RMS power = 0 dB
    jamVar  = 0.0; % Jammer noise variance (0 unless NoiseJamming is active)
    amp_sig = sqrt((10^(snr2Snap / 10)) / Np);
    n_therm = (randn(size(t)) + 1j * randn(size(t))) / sqrt(2) * sigma_n;

    % True Target 2 echo arrival delay (two-way travel time)
    t_true = 2 * r2Snap / c_light;
    s_rx   = makeEcho(t_true, amp_sig, chirpDirSnap) + n_therm;
    rxNote = sprintf('Clean Delayed Echo | SNR = +%.1f dB', snr2Snap);

    % Apply active EW alteration to the received pulse
    if tSnap >= 6 && ewMode == "NoiseJamming"
        jamVar = max(0, (Np * amp_sig^2) / (10^(sj2Snap / 10)) - sigma_n^2);
        n_jam  = (randn(size(t)) + 1j * randn(size(t))) / sqrt(2) * sqrt(jamVar);
        s_rx   = s_rx + n_jam;
        rxNote = sprintf('Buried in Noise | SNR = +%.1f dB, SJNR = %.1f dB', snr2Snap, sj2Snap);

    elseif tSnap >= 6 && ewMode == "FalseTargets"
        t_g1 = t_true - 5.5e-6; % Lead ghost (closer range -> earlier arrival)
        g1Sign = chirpDirSnap;
        if eccmEnabled
            g1Sign = -chirpDirSnap; % Mismatched chirp replayed from prior dwell
        end
        t_g2 = t_true + 6.0e-6; % Trail ghost (farther range -> later arrival)
        amp_ghost = amp_sig * 10^(2 / 20); % +2 dB DRFM repeater gain
        s_rx = s_rx + makeEcho(t_g1, amp_ghost, g1Sign) + makeEcho(t_g2, amp_ghost, chirpDirSnap);
        if eccmEnabled
            rxNote = sprintf('True Echo + 2 Ghosts (Lead Ghost Mismatched) | SNR = +%.1f dB', snr2Snap);
        else
            rxNote = sprintf('True Echo + 2 Matched DRFM Ghosts | SNR = +%.1f dB', snr2Snap);
        end

    elseif tSnap >= 6 && ewMode == "RGPO"
        cycSnap  = mod(tSnap - 6, 18);
        dtWalk   = max(0, min(cycSnap - 2, 12));
        pullSnap = 8 * dtWalk^2;
        biasSnap = eccmEnabled * (chirpDirSnap * chirpCouplingSec * 16 * dtWalk);
        t_rgpo   = t_true + 2 * (pullSnap + biasSnap) / c_light;
        amp_rgpo = amp_sig * 10^(4 / 20); % +4 dB capture gain
        s_rx     = s_rx + makeEcho(t_rgpo, amp_rgpo, chirpDirSnap);
        rxNote   = sprintf('Skin Echo + Walked-Off Repeater (+%.0f m) | SNR = +%.1f dB', pullSnap, snr2Snap);
    end

    % Matched-filter pulse compression (correlate Rx with Tx template)
    h_mf   = conj(fliplr(s_tx(inPulse))) / sqrt(Np);
    mf_out = conv(s_rx, h_mf, 'same');
    mf_dB  = 10 * log10(abs(mf_out).^2 + 1e-12);

    % Adaptive CFAR threshold sits +13.2 dB above the total noise + jamming floor
    cfar_thermal_dB  = 13.2;
    noiseFloor_dB    = 10 * log10(sigma_n^2 + jamVar);
    cfar_adaptive_dB = cfar_thermal_dB + noiseFloor_dB;

    % --- Build High-Contrast Dark-Mode 4-Panel Figure ---
    bgFig  = [0.10 0.10 0.12];
    bgAxes = [0.06 0.06 0.08];
    fgText = [0.92 0.92 0.94];
    colTgt = [0.30 0.90 1.00]; % Bright cyan for True Target marker

    figPulse = figure('Name', 'Pulse Distortion & SNR/SJNR Analysis', 'Color', bgFig, ...
                      'Position', [100, 100, 1180, 740]);

    % Panel 1: Transmitted Pulse
    ax1 = subplot(2, 2, 1);
    plot(t_us, real(s_tx), 'Color', [0.35 0.70 1.0], 'LineWidth', 1.2);
    xlim([0, 25]); ylim([-1.4, 1.4]); grid on;
    if chirpDirSnap > 0, cLabel = 'Up-Chirp'; else, cLabel = 'Down-Chirp'; end
    title(sprintf('1. Original Transmitted Pulse (s_{tx}) [%s]', cLabel), 'Color', fgText);
    xlabel('Time (\mus)', 'Color', fgText); ylabel('Normalized Amplitude', 'Color', fgText);

    % Panel 2: Received Waveform
    ax2 = subplot(2, 2, 2);
    plot(t_us, real(s_rx), 'Color', [1.0 0.45 0.25], 'LineWidth', 0.9);
    hold on;
    xl2 = xline(t_true * 1e6, '--', 'True Target', 'Color', colTgt, 'LineWidth', 1.3);
    xl2.LabelVerticalAlignment = 'bottom';
    xlim([0, Twin * 1e6]); grid on;
    title(sprintf('2. Received Signal (s_{rx}) at t = %.1f s — %s', tSnap, ewMode), 'Color', fgText);
    subtitle(rxNote, 'Color', [0.80 0.80 0.85]);
    xlabel('Two-Way Delay Time (\mus)', 'Color', fgText); ylabel('Amplitude (\sigma_{noise} = 1)', 'Color', fgText);

    % Panel 3: Matched-Filter Output & Adaptive CFAR Threshold
    ax3 = subplot(2, 2, 3);
    plot(t_us, mf_dB, 'Color', [0.25 0.88 0.48], 'LineWidth', 1.2);
    hold on;
    yl3 = yline(cfar_adaptive_dB, '--', sprintf('Adaptive CFAR (+%.1f dB)', cfar_adaptive_dB), ...
                'Color', [1.0 0.35 0.35], 'LineWidth', 1.4);
    yl3.LabelHorizontalAlignment = 'left';
    if jamVar > 0
        yl3Base = yline(cfar_thermal_dB, ':', 'Thermal CFAR (+13.2 dB)', ...
                        'Color', [0.75 0.75 0.75], 'LineWidth', 1.1);
        yl3Base.LabelHorizontalAlignment = 'left';
    end
    xl3 = xline(t_true * 1e6, '--', 'True Target', 'Color', colTgt, 'LineWidth', 1.3);
    xl3.LabelVerticalAlignment = 'bottom';
    xlim([0, Twin * 1e6]);
    ylim([-5, max([45, max(mf_dB) + 6, cfar_adaptive_dB + 6])]); grid on;
    title('3. Matched-Filter Output (Pulse Compression & CFAR)', 'Color', fgText);
    xlabel('Two-Way Delay Time (\mus)', 'Color', fgText); ylabel('Compressed Power (dB)', 'Color', fgText);

    % Panel 4: SNR & SJNR Over Simulation Time
    ax4 = subplot(2, 2, 4);
    plot(history.time, history.snr1_dB, 'Color', [0.35 0.70 1.0], 'LineWidth', 1.4, 'DisplayName', 'Target 1 SNR (dB)');
    hold on;
    plot(history.time, history.snr2_dB, 'Color', [0.25 0.88 0.48], 'LineWidth', 1.4, 'DisplayName', 'Target 2 Thermal SNR (dB)');
    if any(~isnan(history.sj2_dB))
        plot(history.time, history.sj2_dB, 'Color', [1.0 0.35 0.35], 'LineWidth', 1.6, 'DisplayName', 'Target 2 SJNR (dB)');
        yl4 = yline(0, '--', '0 dB Burn-Through', 'Color', [1.0 0.35 0.35], 'HandleVisibility', 'off');
        yl4.LabelHorizontalAlignment = 'left';
    end
    yl4Ref = yline(cfar_thermal_dB, ':', 'CFAR Ref (13.2 dB)', 'Color', [0.75 0.75 0.75], 'HandleVisibility', 'off');
    yl4Ref.LabelHorizontalAlignment = 'left';
    xl4 = xline(tSnap, '--', 'Pulse Snapshot', 'Color', [0.95 0.45 0.95], 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xl4.LabelVerticalAlignment = 'bottom';
    grid on;
    legend('Location', 'best', 'TextColor', fgText, 'Color', bgFig, 'EdgeColor', [0.35 0.35 0.40]);
    title('4. Target SNR & Jamming SJNR Across Flight', 'Color', fgText);
    xlabel('Simulation Time (s)', 'Color', fgText); ylabel('Ratio (dB)', 'Color', fgText);

    % Apply consistent dark-mode styling across all four subplots
    for ax = [ax1, ax2, ax3, ax4]
        set(ax, 'Color', bgAxes, 'XColor', fgText, 'YColor', fgText, ...
                'GridColor', [0.35 0.35 0.40], 'GridAlpha', 0.45);
    end
end

%% 8. [NEW - IMAGING] 2D Radar B-Scope, 2D Adaptive CFAR & Resolution Analysis
if enableImagingFig && ~isempty(history.time)
    rng(42); % Independent reproducible noise field for the 2D B-scope

    % Extract geometry & SNR at the same snapshot time as Section 7
    r1Snap   = history.r1(snapIdx);
    az1Snap  = history.az1(snapIdx);
    az2Snap  = history.az2(snapIdx);
    pos2Snap = history.pos2(snapIdx, :).';
    snr1Snap = history.snr1_dB(snapIdx);

    % --- Build 2D Range-Azimuth Pixel Grid (Oversampled Relative to PSF) ---
    azGrid = -35 : 0.25 : 35;      % 0.25 deg azimuth pixel pitch (281 cols)
    rGrid  = 3000 : 15 : 10000;    % 15 m range pixel pitch (467 rows)
    [AZ, RG] = meshgrid(azGrid, rGrid);

    % 2D Point Spread Function: Gaussian range (FWHM = dR_m) x azimuth (FWHM = beamwidthAz)
    % plus damped -25 dB azimuth sidelobe wings matching sidelobeFloor
    makePSF = @(r0, az0, ampLin) ampLin * ...
        exp(-1.3863 * ((RG - r0) / dR_m).^2) .* ...
        max(exp(-1.3863 * ((mod(AZ - az0 + 180, 360) - 180) / beamwidthAz).^2), ...
            sqrt(sidelobeFloor) * exp(-0.08 * abs((mod(AZ - az0 + 180, 360) - 180) / beamwidthAz)) .* ...
            abs(cos(pi * (mod(AZ - az0 + 180, 360) - 180) / beamwidthAz)));

    % Start with complex thermal noise floor (unit mean power = 0 dB)
    I_complex = (randn(size(RG)) + 1j * randn(size(RG))) / sqrt(2);

    % Add True Target 1 & Target 2 PSF blobs calibrated to their logged SNR
    t1Sig     = makePSF(r1Snap, az1Snap, sqrt(10^(snr1Snap / 10))) * exp(1j * 2 * pi * rand);
    t2Sig     = makePSF(r2Snap, az2Snap, sqrt(10^(snr2Snap / 10))) * exp(1j * 2 * pi * rand);
    I_complex = I_complex + t1Sig + t2Sig;

    % Inject active EW artifacts at tSnap
    ewMarkers   = zeros(0, 2); % [az_deg, range_km] for overlay
    bscopeNote  = sprintf('PSF: %.1f m x %.1f^\\circ | Clean Thermal Noise Floor', dR_m, beamwidthAz);

    if tSnap >= 6 && ewMode == "NoiseJamming"
        % Calibrate jammer floor so sj2Snap = 0 dB places Target 2 exactly at the +13.2 dB CFAR line
        jamVar_main = max(0, 10^((snr2Snap - cfar_thermal_dB - sj2Snap) / 10) - 1.0);
        gJam2D      = max(exp(-2.7726 * ((mod(AZ - az2Snap + 180, 360) - 180) / beamwidthAz).^2), sidelobeFloor);
        I_complex   = I_complex + (randn(size(RG)) + 1j * randn(size(RG))) / sqrt(2) .* sqrt(jamVar_main * gJam2D);
        if isSpotJammer && eccmEnabled
            bscopeNote = sprintf('Spot Jammer Diluted (+9 dB Agility) | Target 2 Burn-Through (SJNR = %+.1f dB)', sj2Snap);
        else
            bscopeNote = sprintf('High-Power Azimuth Noise Strobe | Target 2 Masked (SJNR = %+.1f dB)', sj2Snap);
        end

    elseif tSnap >= 6 && ewMode == "FalseTargets"
        offsetsSnap = [ 600 -1000 0; ...
                       -500  1100 0];
        for g = 1:size(offsetsSnap, 1)
            gPos      = pos2Snap + offsetsSnap(g, :).';
            rG        = norm(gPos);
            azG       = atan2d(gPos(2), gPos(1));
            isPre     = rG < r2Snap;
            gGain_dB  = snr2Snap + 2.0 - (eccmEnabled && isPre) * crossCorrGain_dB;
            I_complex = I_complex + makePSF(rG, azG, sqrt(10^(gGain_dB / 10))) * exp(1j * 2 * pi * rand);
            ewMarkers(end+1, :) = [azG, rG / 1000]; %#ok<SAGROW>
        end
        if eccmEnabled
            bscopeNote = 'DRFM Ghosts: Closer Lead Ghost Suppressed (-25 dB), Trailing Ghost Persists';
        else
            bscopeNote = 'DRFM Ghosts: Both Formation Ghosts Pass Unattenuated (ECCM Off)';
        end

    elseif tSnap >= 6 && ewMode == "RGPO"
        cycSnap = mod(tSnap - 6, 18);
        if cycSnap >= 2 && cycSnap < 14
            dtWalk   = cycSnap - 2;
            pullSnap = 8 * dtWalk^2;
            biasSnap = eccmEnabled * (chirpDirSnap * chirpCouplingSec * 16 * dtWalk);
            rRgpo    = r2Snap + pullSnap + biasSnap;
            ampRgpo  = sqrt(10^((snr2Snap + 4.0) / 10));
            if ~eccmEnabled
                I_complex = I_complex - t2Sig; % Single range gate captured by repeater
            end
            I_complex = I_complex + makePSF(rRgpo, az2Snap, ampRgpo) * exp(1j * 2 * pi * rand);
            ewMarkers(end+1, :) = [az2Snap, rRgpo / 1000];
            bscopeNote = sprintf('RGPO Walk-Off (+%.0f m) | Chirp Bias: %+.1f m', pullSnap, biasSnap);
        end
    end

    I_pow = abs(I_complex).^2;
    I_dB  = 10 * log10(I_pow + 1e-12);

    % --- 2D Local-Window Adaptive CA-CFAR Image Segmentation (Base MATLAB conv2) ---
    guardR = 5; trainR = 16; halfAz = 2; % 110 training cells along range (adapts inside azimuth strobes)
    cfarKernel = ones(2 * trainR + 1, 2 * halfAz + 1);
    cfarKernel((trainR - guardR + 1):(trainR + guardR + 1), :) = 0;

    localNoise   = conv2(I_pow, cfarKernel, 'same') ./ conv2(ones(size(I_pow)), cfarKernel, 'same');
    cfarThresh_P = localNoise * (10^(cfar_thermal_dB / 10));
    detMask2D    = I_pow > cfarThresh_P;
    detExcess_dB = max(0, I_dB - 10 * log10(cfarThresh_P + 1e-12)) .* detMask2D;

    % --- Derived Spatial Resolution & Implied Aperture Metrics ---
    rAxis_km  = 1 : 0.1 : 10;
    dX_az_m   = (rAxis_km * 1000) * deg2rad(beamwidthAz);       % Cross-range resolution (m)
    dR_cur_m  = repmat(dR_m, size(rAxis_km));                   % Current 2.8 MHz range resolution
    dR_10M_m  = repmat(c_light / (2 * 10e6), size(rAxis_km));   % 10 MHz reference range resolution
    lambda_m  = c_light / fc_nom;                               % 0.10 m at 3 GHz
    D_nom_m   = 1.1 * lambda_m / deg2rad(beamwidthAz);          % ~1.05 m tapered AESA aperture
    cellAreaSnap_km2 = (dR_m * (r2Snap * deg2rad(beamwidthAz))) / 1e6;

    % --- Build High-Contrast Dark-Mode 4-Panel Digital Imaging Figure ---
    figImg = figure('Name', 'Digital Imaging Analysis: 2D B-Scope, CA-CFAR & Resolution', ...
                    'Color', bgFig, 'Position', [140, 70, 1220, 760]);

    % Panel 1: Synthetic 2D Radar B-Scope Intensity Image
    axB1 = subplot(2, 2, 1);
    imagesc(azGrid, rGrid / 1000, I_dB);
    set(axB1, 'YDir', 'normal', 'CLim', [0, max(32, snr2Snap + 5)]);
    colormap(axB1, parula);
    cb1 = colorbar(axB1, 'Color', fgText);
    cb1.Label.String = 'Intensity (dB)'; cb1.Label.Color = fgText;
    hold on;
    plot([az1Snap, az2Snap], [r1Snap, r2Snap] / 1000, 'o', 'Color', colTgt, ...
         'MarkerSize', 8, 'LineWidth', 1.4, 'DisplayName', 'True Aircraft');
    if ~isempty(ewMarkers)
        plot(ewMarkers(:, 1), ewMarkers(:, 2), '^', 'Color', [1.0 0.30 0.30], ...
             'MarkerSize', 7, 'LineWidth', 1.4, 'DisplayName', 'EW Artifact');
    end
    title(sprintf('1. 2D Radar B-Scope Image (t = %.1f s | %s)', tSnap, ewMode), 'Color', fgText);
    subtitle(bscopeNote, 'Color', [0.80 0.80 0.85]);
    xlabel('Azimuth (deg)', 'Color', fgText); ylabel('Slant Range (km)', 'Color', fgText);
    legend('Location', 'northwest', 'TextColor', fgText, 'Color', bgFig, 'EdgeColor', [0.35 0.35 0.40]);

    % Panel 2: 2D Adaptive CA-CFAR Thresholded Detection Map
    axB2 = subplot(2, 2, 2);
    imagesc(azGrid, rGrid / 1000, detExcess_dB);
    set(axB2, 'YDir', 'normal', 'CLim', [0, 18]);
    colormap(axB2, hot);
    cb2 = colorbar(axB2, 'Color', fgText);
    cb2.Label.String = 'Excess Over CFAR (dB)'; cb2.Label.Color = fgText;
    hold on;
    plot([az1Snap, az2Snap], [r1Snap, r2Snap] / 1000, 'o', 'Color', colTgt, ...
         'MarkerSize', 8, 'LineWidth', 1.3, 'DisplayName', 'True Aircraft');
    if ~isempty(ewMarkers)
        plot(ewMarkers(:, 1), ewMarkers(:, 2), '^', 'Color', [0.95 0.45 0.95], ...
             'MarkerSize', 7, 'LineWidth', 1.3, 'DisplayName', 'EW Artifact');
    end
    title('2. 2D Adaptive CA-CFAR Segmentation (+13.2 dB Local Floor)', 'Color', fgText);
    subtitle(sprintf('Detected Pixels: %d | Window: 33x5 px (110 training cells)', nnz(detMask2D)), ...
             'Color', [0.80 0.80 0.85]);
    xlabel('Azimuth (deg)', 'Color', fgText); ylabel('Slant Range (km)', 'Color', fgText);
    legend('Location', 'northwest', 'TextColor', fgText, 'Color', bgFig, 'EdgeColor', [0.35 0.35 0.40]);

    % Panel 3: Spatially Varying Resolution Cell vs. Slant Range
    axB3 = subplot(2, 2, 3);
    r2MinKm = min(history.r2) / 1000;
    r2MaxKm = max(history.r2) / 1000;
    patch([r2MinKm, r2MaxKm, r2MaxKm, r2MinKm], [0, 0, 1150, 1150], [0.25 0.88 0.48], ...
          'FaceAlpha', 0.10, 'EdgeColor', 'none', 'DisplayName', 'Target 2 Flight Band');
    hold on;
    plot(rAxis_km, dX_az_m, 'Color', [1.0 0.55 0.25], 'LineWidth', 1.8, ...
         'DisplayName', sprintf('Cross-Range \\Delta x_{az} (%.0f^\\circ Beam)', beamwidthAz));
    plot(rAxis_km, dR_cur_m, 'Color', [0.35 0.70 1.0], 'LineWidth', 1.8, ...
         'DisplayName', sprintf('Range \\Delta R (%.1f MHz BW = %.1f m)', Bw/1e6, dR_m));
    plot(rAxis_km, dR_10M_m, '--', 'Color', [0.70 0.70 0.75], 'LineWidth', 1.2, ...
         'DisplayName', '10 MHz Reference (\Delta R = 15.0 m)');
    xlR = xline(r2Snap / 1000, '--', sprintf('t=%.1fs (%.2f km)', tSnap, r2Snap/1000), ...
                'Color', [0.95 0.45 0.95], 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xlR.LabelVerticalAlignment = 'top';
    xlim([1, 10]); ylim([0, 1150]); grid on;
    title('3. Spatially Varying PSF Resolution vs. Slant Range', 'Color', fgText);
    subtitle(sprintf('Nominal %.1f GHz S-Band (D \\approx %.2f m) | Cell Area at t=%.1fs: %.3f km^2', ...
             fc_nom/1e9, D_nom_m, tSnap, cellAreaSnap_km2), 'Color', [0.80 0.80 0.85]);
    xlabel('Slant Range (km)', 'Color', fgText); ylabel('Resolution Cell Width (m)', 'Color', fgText);
    legend('Location', 'northwest', 'TextColor', fgText, 'Color', bgFig, 'EdgeColor', [0.35 0.35 0.40]);

    % Panel 4: Empirical 3D Localization Error (Sub-Resolution) & False Tracks
    axB4 = subplot(2, 2, 4);
    yyaxis(axB4, 'left');
    plot(history.time, history.rmse1, 'Color', [0.35 0.70 1.0], 'LineWidth', 1.3, ...
         'DisplayName', 'Target 1 3D Error (m)');
    hold on;
    plot(history.time, history.rmse2, 'Color', [0.25 0.88 0.48], 'LineWidth', 1.5, ...
         'DisplayName', 'Target 2 3D Error (m)');
    yline(dR_m, '--', sprintf('\\Delta R = %.1f m', dR_m), 'Color', [0.95 0.80 0.30], ...
          'LineWidth', 1.2, 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
    xline(6, ':', 'EW On', 'Color', [0.80 0.80 0.85], 'LineWidth', 1.1, ...
          'LabelVerticalAlignment', 'top', 'HandleVisibility', 'off');
    ylim([0, 260]);
    ylabel('3D Localization Error (m)', 'Color', fgText);
    axB4.YColor = fgText;

    yyaxis(axB4, 'right');
    stairs(history.time, history.falseTracks, 'Color', [1.0 0.35 0.35], 'LineWidth', 1.2, ...
           'DisplayName', 'False Tracks / Dwell');
    ylim([0, max(3, max(history.falseTracks) + 1)]);
    ylabel('Confirmed False Tracks', 'Color', [1.0 0.45 0.45]);
    axB4.YColor = [1.0 0.45 0.45];

    xlim([0, history.time(end)]); grid on;
    title('4. Empirical Sub-Resolution Tracking Error & False Tracks', 'Color', fgText);
    subtitle(sprintf('Mean Cross-Range Cell: %.0f m vs. Mean Tgt 2 3D Error: %.1f m', ...
             mean(history.r2) * deg2rad(beamwidthAz), mean(history.rmse2(activeMask), 'omitnan')), ...
             'Color', [0.80 0.80 0.85]);
    xlabel('Simulation Time (s)', 'Color', fgText);
    legend('Location', 'northwest', 'TextColor', fgText, 'Color', bgFig, 'EdgeColor', [0.35 0.35 0.40]);

    % Apply consistent dark-mode styling
    for ax = [axB1, axB2, axB3]
        set(ax, 'Color', bgAxes, 'XColor', fgText, 'YColor', fgText, ...
                'GridColor', [0.35 0.35 0.40], 'GridAlpha', 0.45);
    end
    set(axB4, 'Color', bgAxes, 'XColor', fgText, ...
              'GridColor', [0.35 0.35 0.40], 'GridAlpha', 0.45);
end