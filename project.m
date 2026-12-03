%% Ground-Based AESA Phased Array Radar Tracking 2 Air Targets (Baseline - No Jamming)
% Uses Phased Array System Toolbox & Sensor Fusion and Tracking Toolbox
clear; clc; close all;

%% 1. Radar System Parameters
fc          = 3e9;              % S-band ground surveillance radar (3 GHz)
c           = physconst('LightSpeed');
lambda      = c / fc;
fs          = 10e6;             % 10 MHz sampling rate (15 m range resolution)
prf         = 10e3;             % 10 kHz PRF (15 km unambiguous range)
pulseWidth  = 10e-6;            % 10 us pulse width
sweepBW     = 8e6;              % 8 MHz LFM chirp bandwidth
numPulses   = 8;                % 8 pulses per coherent dwell (+9 dB Doppler gain)
cpiTime     = numPulses / prf;  % 0.8 ms per CPI
dwellPeriod = 0.025;            % 25 ms per beam dwell (0.60 s per 24-beam sweep)

% Smooth back-and-forth AESA electronic scan (-60 to +60 deg and back)
scanPass1    = -60:5:60;        % 25 beams (left-to-right)
scanPass2    = 55:-5:-55;       % 23 beams (right-to-left, no double-dwell at ends)
scanSchedule = [scanPass1, scanPass2];
numSched     = length(scanSchedule);
beamsPerPass = 24;              % Update tracker at the end of every 24-beam sweep (0.60 s)

%% 2. AESA Phased Array, Tx/Rx Hardware & Propagation Channel
% 8-element Uniform Linear Array (ULA) along East-West ('y'), facing North ('+x')
numElements = 8;
aesaArray = phased.ULA( ...
    'NumElements', numElements, ...
    'ElementSpacing', lambda / 2, ...
    'ArrayAxis', 'y', ...
    'Element', phased.IsotropicAntennaElement('FrequencyRange', [2e9 4e9], 'BackBaffled', true));

waveform = phased.LinearFMWaveform( ...
    'SampleRate', fs, ...
    'PulseWidth', pulseWidth, ...
    'PRF', prf, ...
    'SweepBandwidth', sweepBW, ...
    'SweepDirection', 'Up', ...
    'OutputFormat', 'Pulses', ...
    'NumPulses', 1);

% Calibrated power/gain (~25 dB post-integration SNR: 100% Pd, sidelobes below noise)
transmitter = phased.Transmitter('PeakPower', 10e3, 'Gain', 12);

radiator = phased.Radiator( ...
    'Sensor', aesaArray, ...
    'OperatingFrequency', fc, ...
    'WeightsInputPort', true);

collector = phased.Collector( ...
    'Sensor', aesaArray, ...
    'OperatingFrequency', fc);

receiver = phased.ReceiverPreamp( ...
    'Gain', 30, ...
    'NoiseFigure', 4, ...
    'SampleRate', fs);

channel = phased.FreeSpace( ...
    'SampleRate', fs, ...
    'OperatingFrequency', fc, ...
    'TwoWayPropagation', true);

%% 2b. Static Transmitted Waveform Preview (Computed Once Before Simulation)
refPulse = waveform();
reset(waveform);

numPulseSamples = round(pulseWidth * fs);
pulseSlice      = refPulse(1:numPulseSamples);

osFactor   = 16;
fsPlot     = fs * osFactor;
pulseDense = resample(pulseSlice, osFactor, 1);
tPulse_us  = (0:length(pulseDense)-1) / fsPlot * 1e6;

figure('Name', 'Transmitted LFM Chirp Waveform (Static)', 'Position', [860 460 620 420]);
subplot(2, 1, 1);
plot(tPulse_us, real(pulseDense), 'b-', 'LineWidth', 1.1);
grid on;
xlabel('Time (\mus)');
ylabel('Amplitude (V)');
title(sprintf('Transmitted LFM Pulse (PW = %.0f \\mus, BW = %.1f MHz)', pulseWidth*1e6, sweepBW/1e6));
xlim([0 pulseWidth*1e6]);

subplot(2, 1, 2);
spectrogram(pulseDense, 128, 120, 512, fsPlot, 'centered', 'yaxis');
ylim([-sweepBW/1e6, sweepBW/1e6]);
title('Chirp Time-Frequency Sweep');

%% 3. Ground Radar & Two Air Targets (Target 2 = Future Jammer Aircraft)
radarPlat = phased.Platform('InitialPosition', [0; 0; 0], 'Velocity', [0; 0; 0]);

% Coordinates: X = East (cross-range), Y = North (down-range), Z = Altitude (m)
% Target 1: Strike aircraft inbound from NW (~ -20.6 deg from North)
% Target 2: Escort jammer aircraft screening from NE (~ +21.3 deg from North)
targetPlats = phased.Platform( ...
    'InitialPosition', [-3200,  2800; ...   % X (m)
                         8500,  7200; ...   % Y (m)
                         2000,  2500], ...  % Z altitude (m)
    'Velocity',        [  140,  -160; ...   % Vx (m/s)
                         -190,   -80; ...   % Vy (m/s)
                            0,     0]);     % Vz (m/s)

targets = phased.RadarTarget( ...
    'MeanRCS', [12, 18], ...
    'OperatingFrequency', fc);

%% 4. Precompute Two-Way Tapered Steering Tables, Matched Filter, CFAR & Tracker
taperWin  = hamming(numElements); % -84 dB two-way sidelobes with all 8 elements active
taperNorm = taperWin / norm(taperWin);

steerVecObj = phased.SteeringVector('SensorArray', aesaArray);

% Precompute matched Tx & Rx steering weights (both use conj(sv) so Tx & Rx align)
txWeightsTable = complex(zeros(numElements, numSched));
rxWeightsTable = complex(zeros(numElements, numSched));
for idx = 1:numSched
    sv = steerVecObj(fc, [-scanSchedule(idx); 0]);
    txWeightsTable(:, idx) = conj(sv) .* taperNorm;
    rxWeightsTable(:, idx) = conj(sv) .* taperNorm;
end

% Kaiser-weighted matched filter suppresses range sidelobes to -60 dB
mfCoeff   = getMatchedFilter(waveform);
mfCoeff   = mfCoeff .* kaiser(length(mfCoeff), 6);
delaySamp = floor(length(mfCoeff) / 2);

samplesPerPulse = round(fs / prf);
rangeAxis       = (0:samplesPerPulse-1)' * (c / (2 * fs));

% Wider guard band (+/-120 m) prevents range sidelobes from triggering extra hits
cfar1D = phased.CFARDetector( ...
    'NumGuardCells', 16, ...
    'NumTrainingCells', 24, ...
    'ProbabilityFalseAlarm', 1e-10);

maxRangeKm = 12;
halfWin    = cfar1D.NumGuardCells/2 + cfar1D.NumTrainingCells/2;
minRIdx    = max(halfWin + 1, find(rangeAxis >= 500, 1));
maxRIdx    = min(samplesPerPulse - halfWin, find(rangeAxis <= maxRangeKm*1e3, 1, 'last'));
cutIdx     = (minRIdx:maxRIdx)';

tracker = trackerGNN( ...
    'FilterInitializationFcn', @initcvekf, ...
    'AssignmentThreshold', 200, ...
    'ConfirmationThreshold', [3 4], ...
    'DeletionThreshold', [2 2]);

%% 5. Initialize Ground Radar PPI Display
figPPI = figure('Name', 'Ground Air-Defense AESA Radar PPI', 'Color', 'k', 'Position', [80 80 760 760]);
ax = axes('Parent', figPPI, 'Color', 'k', 'XColor', [0 0.85 0], 'YColor', [0 0.85 0]);
hold(ax, 'on'); axis(ax, 'equal');
xlim(ax, [-maxRangeKm maxRangeKm]);
ylim(ax, [-1 maxRangeKm]);
xlabel(ax, 'East / Cross-Range (km)', 'Color', [0 0.9 0]);
ylabel(ax, 'North / Down-Range (km)', 'Color', [0 0.9 0]);
hTitle = title(ax, 'GROUND AESA SURVEILLANCE RADAR  |  CLEAN (NO JAMMING)', ...
    'Color', [0 1 0], 'FontName', 'FixedWidth', 'FontSize', 11);

thetaArc = linspace(0, pi, 200);
for rRing = 2:2:maxRangeKm
    plot(ax, rRing*cos(thetaArc), rRing*sin(thetaArc), ':', 'Color', [0 0.45 0], 'LineWidth', 1);
    text(ax, 0.2, rRing - 0.25, sprintf('%d km', rRing), 'Color', [0 0.65 0], 'FontSize', 8);
end
for azDeg = -60:30:60
    azMath = deg2rad(90 - azDeg);
    plot(ax, [0 maxRangeKm*cos(azMath)], [0 maxRangeKm*sin(azMath)], ':', 'Color', [0 0.35 0]);
    text(ax, (maxRangeKm+0.4)*cos(azMath), (maxRangeKm+0.4)*sin(azMath), ...
        sprintf('%+d°', azDeg), 'Color', [0 0.7 0], 'FontSize', 8, 'HorizontalAlignment', 'center');
end
plot(ax, 0, 0, '^', 'MarkerSize', 10, 'MarkerFaceColor', [0 1 0], 'MarkerEdgeColor', 'w');

hBeamCone = patch(ax, nan, nan, [0 1 0], 'FaceAlpha', 0.14, 'EdgeColor', 'none');
hSweep    = plot(ax, [0 0], [0 maxRangeKm], '-', 'Color', [0.2 1 0.2], 'LineWidth', 2);
hTrail    = plot(ax, nan, nan, '.', 'Color', [0 0.65 0.3], 'MarkerSize', 7);
hTrueTgts = plot(ax, nan, nan, 'd', 'MarkerSize', 8, 'LineWidth', 1.4, ...
    'MarkerEdgeColor', [1 0.85 0], 'MarkerFaceColor', [0.45 0.35 0]);
hBlips    = plot(ax, nan, nan, 's', 'MarkerSize', 7, 'MarkerEdgeColor', [0 1 0], 'MarkerFaceColor', [0 0.4 0]);
hTracks   = plot(ax, nan, nan, 'o', 'MarkerSize', 13, 'LineWidth', 2, 'Color', [0 1 1]);
hVelVec   = quiver(ax, nan, nan, nan, nan, 0, 'Color', [0 1 1], 'LineWidth', 1.5, 'MaxHeadSize', 0.5);
hJamLine  = plot(ax, nan, nan, '--', 'Color', [1 0.25 0.25], 'LineWidth', 1.8);
hLabels   = gobjects(0);

legend(ax, [hTracks, hTrueTgts, hBlips, hSweep], ...
    {'Confirmed Radar Track', 'True Aircraft Position', 'Raw CFAR Detection', 'Active AESA Beam'}, ...
    'Location', 'northwest', 'TextColor', [0.85 1 0.85], ...
    'Color', [0.05 0.08 0.05], 'EdgeColor', [0 0.5 0], 'FontSize', 8);

trailX = []; trailY = [];
sweepDetBuffer  = [];
confirmedTracks = objectTrack.empty;
tgtPos = targetPlats.InitialPosition;

%% 6. Main Simulation Loop Across AESA Beam Dwells (Runs Until Window Closed)
rxCubeArray = complex(zeros(samplesPerPulse, numPulses, numElements));
simTime  = 0;
dwellIdx = 0;

while ishandle(figPPI)
    dwellIdx = dwellIdx + 1;
    
    schedPos  = mod(dwellIdx - 1, numSched) + 1;
    scanAzDeg = scanSchedule(schedPos);
    txWeights = txWeightsTable(:, schedPos);
    rxWeights = rxWeightsTable(:, schedPos);
    
    if dwellIdx > 1
        dtDwell = dwellPeriod - cpiTime;
        radarPlat(dtDwell);
        targetPlats(dtDwell);
        simTime = simTime + dtDwell;
    end
    
    % --- Step A: Transmit Steered AESA Beam & Collect Coherent Pulse Cube ---
    for m = 1:numPulses
        txPulse = waveform();
        txSig   = transmitter(txPulse);
        
        [radarPos, radarVel] = radarPlat(1 / prf);
        [tgtPos, tgtVel]     = targetPlats(1 / prf);
        simTime = simTime + 1 / prf;
        
        % Map world (East=X, North=Y, Up=Z) to array local frame (Boresight=+X, ArrayAxis=+Y)
        relPos   = tgtPos - radarPos;
        localPos = [relPos(2, :); -relPos(1, :); relPos(3, :)];
        [~, tgtAng] = rangeangle(localPos, [0; 0; 0]);
        
        radSig  = radiator(txSig, tgtAng, txWeights);
        propSig = channel(radSig, radarPos, tgtPos, radarVel, tgtVel);
        reflSig = targets(propSig);
        colSig  = collector(reflSig, tgtAng);
        
        % --- HOOK FOR JAMMER AIRCRAFT (TARGET 2) ---
        jammerSig = complex(zeros(size(colSig)));
        
        rxCubeArray(:, m, :) = receiver(colSig + jammerSig);
    end
    
    % --- Step B: Coherent Receive Beamforming, Matched Filter & Doppler FFT ---
    beamPulses = reshape(rxCubeArray, samplesPerPulse * numPulses, numElements) * rxWeights;
    beamPulses = reshape(beamPulses, samplesPerPulse, numPulses);
    
    mfOut = filter(mfCoeff, 1, beamPulses, [], 1);
    mfOut = [mfOut(delaySamp+1:end, :); zeros(delaySamp, numPulses)];
    
    % 16-point coherent Doppler FFT across the 8 pulses
    rangePower = max(abs(fft(mfOut, 16, 2)).^2, [], 2);
    
    % --- Step C: 1D Range CFAR Detection Along Active Beam ---
    detMask = cfar1D(rangePower, cutIdx);
    detBins = cutIdx(detMask);
    
    dwellDetX = []; dwellDetY = [];
    if ~isempty(detBins)
        breaks = [1; find(diff(detBins) > 6) + 1; numel(detBins) + 1];
        for b = 1:(numel(breaks) - 1)
            segBins = detBins(breaks(b):(breaks(b+1) - 1));
            wRaw    = rangePower(segBins);
            peakPow = max(wRaw);
            rMeas   = sum((wRaw / sum(wRaw)) .* rangeAxis(segBins));
            
            dwellDetX(end+1) = rMeas * sind(scanAzDeg); %#ok<AGROW>
            dwellDetY(end+1) = rMeas * cosd(scanAzDeg); %#ok<AGROW>
            sweepDetBuffer(end+1, :) = [rMeas, scanAzDeg, peakPow]; %#ok<AGROW>
        end
    end
    
    % --- Step D: Peak-Sorted Cluster Merging & GNN Tracker Update ---
    if mod(dwellIdx, beamsPerPass) == 0
        detections = {};
        if ~isempty(sweepDetBuffer)
            % Sort strongest peak first so true boresight hits anchor each cluster
            [~, sortIdx] = sort(sweepDetBuffer(:, 3), 'descend');
            bufSorted = sweepDetBuffer(sortIdx, :);
            
            used = false(size(bufSorted, 1), 1);
            for k = 1:size(bufSorted, 1)
                if used(k), continue; end
                grp = find(~used & ...
                    abs(bufSorted(:, 1) - bufSorted(k, 1)) <= 600 & ...
                    abs(bufSorted(:, 2) - bufSorted(k, 2)) <= 25);
                used(grp) = true;
                
                wk     = bufSorted(grp, 3);
                wk     = wk / sum(wk);
                rCent  = sum(wk .* bufSorted(grp, 1));
                azCent = sum(wk .* bufSorted(grp, 2));
                
                xMeas = rCent * sind(azCent);
                yMeas = rCent * cosd(azCent);
                
                sigmaR  = 25;
                sigmaAz = deg2rad(1.5);
                R_cov = diag([(sigmaR*sind(azCent))^2 + (rCent*cosd(azCent)*sigmaAz)^2 + 20^2, ...
                              (sigmaR*cosd(azCent))^2 + (rCent*sind(azCent)*sigmaAz)^2 + 20^2, ...
                              50^2]);
                
                detections{end+1} = objectDetection(simTime, [xMeas; yMeas; 0], ...
                    'MeasurementNoise', R_cov); %#ok<SAGROW>
            end
        end
        sweepDetBuffer = [];
        
        if isLocked(tracker) || ~isempty(detections)
            confirmedTracks = tracker(detections, simTime);
        else
            confirmedTracks = objectTrack.empty;
        end
        
        % Update track graphics & labels once per pass
        if ~ishandle(figPPI), break; end
        delete(hLabels);
        hLabels = gobjects(0);
        if ~isempty(confirmedTracks)
            tx  = arrayfun(@(t) t.State(1)/1e3, confirmedTracks(:).');
            tvx = arrayfun(@(t) t.State(2)/1e3, confirmedTracks(:).');
            ty  = arrayfun(@(t) t.State(3)/1e3, confirmedTracks(:).');
            tvy = arrayfun(@(t) t.State(4)/1e3, confirmedTracks(:).');
            
            set(hTracks, 'XData', tx, 'YData', ty);
            set(hVelVec, 'XData', tx, 'YData', ty, 'UData', tvx*4, 'VData', tvy*4);
            
            trailX = [trailX, tx]; %#ok<AGROW>
            trailY = [trailY, ty]; %#ok<AGROW>
            if numel(trailX) > 120
                trailX(1:end-120) = [];
                trailY(1:end-120) = [];
            end
            set(hTrail, 'XData', trailX, 'YData', trailY);
            
            for k = 1:numel(confirmedTracks)
                spd = hypot(confirmedTracks(k).State(2), confirmedTracks(k).State(4));
                hLabels(k) = text(ax, tx(k) + 0.25, ty(k) + 0.25, ...
                    sprintf('TRK %d (%.0f m/s)', confirmedTracks(k).TrackID, spd), ...
                    'Color', [0 1 1], 'FontSize', 8, 'FontName', 'FixedWidth');
            end
        else
            set(hTracks, 'XData', nan, 'YData', nan);
            set(hVelVec, 'XData', nan, 'YData', nan, 'UData', nan, 'VData', nan);
        end
    end
    
    % --- Step E: Update Active Beam Cone, True Targets & Live Blips ---
    if ~ishandle(figPPI), break; end
    
    beamMath = deg2rad(90 - scanAzDeg);
    coneMath = deg2rad(90 - linspace(scanAzDeg - 6.5, scanAzDeg + 6.5, 16));
    set(hBeamCone, 'XData', [0, maxRangeKm*cos(coneMath), 0], 'YData', [0, maxRangeKm*sin(coneMath), 0]);
    set(hSweep, 'XData', [0 maxRangeKm*cos(beamMath)], 'YData', [0 maxRangeKm*sin(beamMath)]);
    set(hTrueTgts, 'XData', tgtPos(1, :)/1e3, 'YData', tgtPos(2, :)/1e3);
    
    if ~isempty(dwellDetX)
        set(hBlips, 'XData', dwellDetX/1e3, 'YData', dwellDetY/1e3);
    else
        set(hBlips, 'XData', nan, 'YData', nan);
    end
    
    set(hTitle, 'String', sprintf('GROUND AESA RADAR  |  BEAM: %+3d°  |  t = %.2f s  |  ACTIVE TRACKS: %d', ...
        scanAzDeg, simTime, numel(confirmedTracks)));
    drawnow limitrate;
end