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

% --- Waveform Diversity ECCM Parameters ---
eccmEnabled      = true;   % Toggle waveform diversity ECCM on/off
numWaveforms     = 8;      % Size of orthogonal waveform library
crossCorrGain_dB = 25;     % Matched-filter rejection for mismatched waveforms (dB)
chirpCouplingSec = 0.25;   % Range-Doppler coupling constant (s) for up/down LFM chirps
chirpGateThresh  = 25;     % Max velocity-compensated range jump on chirp flip (m)
isSpotJammer     = true;  % false = Barrage Noise (ECCM ineffective); true = Spot Noise

dwellCount       = 0;             % Tracks current dwell index for waveform hopping
tgt2Chirp        = 1;             % Tracks per-target AESA chirp alternation on Target 2
prevTargetObs    = zeros(0, 6);   % Rolling history: [simTime, range, az, chirpSign, rangeRate, hasVel]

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
history = struct('time', [], 'r2', [], 'snr1_dB', [], 'snr2_dB', [], 'sj2_dB', [], ... % [NEW - METRICS]
                 'rmse1', [], 'rmse2', [], 'falseTracks', [], 'rejectedDets', []); % [NEW - METRICS]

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
    history.r2(end+1)           = r2;            % [NEW - METRICS]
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
    c_light = 3e8;

    % Pick representative active-EW snapshot (t = 16.5 s, or last recorded time if closed early)
    snapTarget = min(16.5, history.time(end));
    [~, snapIdx] = min(abs(history.time - snapTarget));
    tSnap    = history.time(snapIdx);
    r2Snap   = history.r2(snapIdx);
    snr2Snap = history.snr2_dB(snapIdx);
    sj2Snap  = history.sj2_dB(snapIdx);

    % --- Synthesize Baseband/IF LFM Radar Pulse (10 us pulse, 2.8 MHz sweep) ---
    fs      = 20e6;   % 20 MHz sampling rate (5.5x Nyquist)
    Tp      = 10e-6;  % 10 us pulse duration
    Bw      = 2.8e6;  % 2.8 MHz chirp bandwidth (BTp = 28 -> +14.5 dB compression gain)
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
    lgd = legend('Location', 'best', 'TextColor', fgText, 'Color', bgFig, 'EdgeColor', [0.35 0.35 0.40]);
    title('4. Target SNR & Jamming SJNR Across Flight', 'Color', fgText);
    xlabel('Simulation Time (s)', 'Color', fgText); ylabel('Ratio (dB)', 'Color', fgText);

    % Apply consistent dark-mode styling across all four subplots
    for ax = [ax1, ax2, ax3, ax4]
        set(ax, 'Color', bgAxes, 'XColor', fgText, 'YColor', fgText, ...
                'GridColor', [0.35 0.35 0.40], 'GridAlpha', 0.45);
    end
end