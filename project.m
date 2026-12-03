%% Ground-Based Phased Array Radar Tracking 2 Air Targets (Baseline - No Jamming)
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
numPulses   = 16;               % 16 pulses per CPI
cpiTime     = numPulses / prf;  % 1.6 ms per CPI
numCPIs     = 100;               % Total radar scans
scanPeriod  = 0.25;             % 0.25 s per scan (15 s total scenario)
azGrid      = -60:1:60;         % 1-deg azimuth search grid (-60 to +60 deg from North)

%% 2. Phased Array, Tx/Rx Hardware & Propagation Channel
% 8-element Uniform Linear Array (ULA) along East-West ('y'), facing North ('+x')
numElements = 8;
rxArray = phased.ULA( ...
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

transmitter = phased.Transmitter('PeakPower', 25e3, 'Gain', 32); % <--- UPDATED: Prevents sidelobe saturation

txElement = phased.IsotropicAntennaElement('FrequencyRange', [2e9 4e9], 'BackBaffled', true);
radiator  = phased.Radiator('Sensor', txElement, 'OperatingFrequency', fc);
collector = phased.Collector('Sensor', rxArray, 'OperatingFrequency', fc);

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

%% 4. Tapered Steering Vector, 2D CFAR & 2D GNN Tracker
taperWin = hamming(numElements); % Suppresses ULA azimuth sidelobes to -42 dB

% Use phased.SteeringVector directly from rxArray with matching sign
steerVecObj = phased.SteeringVector('SensorArray', rxArray);
localAzGrid = -azGrid; % Clockwise from North (+Y) = -localAz around +Z
steerMat = steerVecObj(fc, [localAzGrid; zeros(size(localAzGrid))]) / sqrt(numElements);

cfar2D = phased.CFARDetector2D( ...
    'GuardBandSize', [4 10], ...
    'TrainingBandSize', [8 12], ...
    'ProbabilityFalseAlarm', 1e-9); % <--- UPDATED: Tighter CFAR threshold eliminates noise spikes

tracker = trackerGNN( ...
    'FilterInitializationFcn', @initcvekf, ...
    'AssignmentThreshold', 80, ...
    'ConfirmationThreshold', [2 3], ...
    'DeletionThreshold', [3 3]); % <--- UPDATED: Drops coasting ghost tracks faster

%% 5. Initialize Ground Radar PPI Display
maxRangeKm = 12;
figPPI = figure('Name', 'Ground Air-Defense Radar PPI', 'Color', 'k', 'Position', [80 80 760 760]);
ax = axes('Parent', figPPI, 'Color', 'k', 'XColor', [0 0.85 0], 'YColor', [0 0.85 0]);
hold(ax, 'on'); axis(ax, 'equal');
xlim(ax, [-maxRangeKm maxRangeKm]);
ylim(ax, [-1 maxRangeKm]);
xlabel(ax, 'East / Cross-Range (km)', 'Color', [0 0.9 0]);
ylabel(ax, 'North / Down-Range (km)', 'Color', [0 0.9 0]);
hTitle = title(ax, 'GROUND SURVEILLANCE RADAR  |  CLEAN (NO JAMMING)', ...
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

hSweep   = plot(ax, [0 0], [0 maxRangeKm], '-', 'Color', [0.2 1 0.2], 'LineWidth', 2);
hTrail   = plot(ax, nan, nan, '.', 'Color', [0 0.55 0.2], 'MarkerSize', 6);
hBlips   = plot(ax, nan, nan, 's', 'MarkerSize', 7, 'MarkerEdgeColor', [0 1 0], 'MarkerFaceColor', [0 0.4 0]);
hTracks  = plot(ax, nan, nan, 'o', 'MarkerSize', 13, 'LineWidth', 2, 'Color', [0 1 1]);
hVelVec  = quiver(ax, nan, nan, nan, nan, 0, 'Color', [0 1 1], 'LineWidth', 1.5, 'MaxHeadSize', 0.5);
hJamLine = plot(ax, nan, nan, '--', 'Color', [1 0.25 0.25], 'LineWidth', 1.8);
hLabels  = gobjects(0);

trailX = []; trailY = [];

%% 6. Main Simulation Loop Across CPIs
samplesPerPulse = round(fs / prf);
rxCubeArray = complex(zeros(samplesPerPulse, numPulses, numElements));
simTime = 0;

for cpi = 1:numCPIs
    if cpi > 1
        dtScan = scanPeriod - cpiTime;
        radarPlat(dtScan);
        targetPlats(dtScan);
        simTime = simTime + dtScan;
    end
    
    % --- Step A: Collect Multi-Channel Pulse Cube Across 8-Element Array ---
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
        
        radSig  = radiator(txSig, tgtAng);
        propSig = channel(radSig, radarPos, tgtPos, radarVel, tgtVel);
        reflSig = targets(propSig);
        colSig  = collector(reflSig, tgtAng);
        
        % --- HOOK FOR JAMMER AIRCRAFT (TARGET 2) ---
        jammerSig = complex(zeros(size(colSig)));
        
        rxCubeArray(:, m, :) = receiver(colSig + jammerSig);
    end
    
    % --- Step B: Tapered Digital Beamforming Across Azimuth Grid ---
    mfCoeff = getMatchedFilter(waveform);
    mfCoeff = mfCoeff .* hamming(length(mfCoeff));
    numAz   = length(azGrid);
    
    pulse0 = squeeze(rxCubeArray(:, 1, :)) .* taperWin.';
    
    mfChannels = filter(mfCoeff, 1, pulse0);
    delaySamp  = floor(length(mfCoeff) / 2);
    mfChannels = [mfChannels(delaySamp+1:end, :); zeros(delaySamp, numElements)];
    
    % Apply steering weights (no extra conj so beamformer matches collector phase)
    raPower = abs(mfChannels * steerMat).^2;
    
    % --- Step C: 2D CFAR + Connected-Blob Centroid Extractor ---
    guard = cfar2D.GuardBandSize;
    train = cfar2D.TrainingBandSize;
    mR = guard(1) + train(1);
    mA = guard(2) + train(2);
    
    rangeAxis = (0:samplesPerPulse-1)' * (c / (2 * fs));
    minRIdx = max(mR + 1, find(rangeAxis >= 500, 1));
    maxRIdx = min(size(raPower, 1) - mR, find(rangeAxis <= maxRangeKm*1e3, 1, 'last'));
    
    [rIdx, aIdx] = meshgrid(minRIdx:maxRIdx, (mA+1):(numAz-mA));
    cutIdx = [rIdx(:)'; aIdx(:)'];
    
    detMask = cfar2D(raPower, cutIdx);
    
    detMap = false(size(raPower));
    linCut = sub2ind(size(raPower), cutIdx(1, detMask), cutIdx(2, detMask));
    detMap(linCut) = true;
    
    [rAll, aAll] = find(detMap);
    visited = false(size(rAll));
    detections = {};
    detX = []; detY = [];
    
    for idx = 1:numel(rAll)
        if visited(idx), continue; end
        cluster = idx;
        visited(idx) = true;
        ptr = 1;
        while ptr <= numel(cluster)
            cur = cluster(ptr);
            neighbors = find(~visited & abs(rAll - rAll(cur)) <= 6 & abs(aAll - aAll(cur)) <= 15);
            visited(neighbors) = true;
            cluster = [cluster; neighbors]; %#ok<AGROW>
            ptr = ptr + 1;
        end
        
        if numel(cluster) < 5 % <--- UPDATED: Filters out small random noise clusters
            continue;
        end
        
        cR = rAll(cluster);
        cA = aAll(cluster);
        w  = raPower(sub2ind(size(raPower), cR, cA));
        w  = w / sum(w);
        
        rMeas  = sum(w .* rangeAxis(cR));
        azMeas = sum(w .* azGrid(cA)');
        
        xMeas = rMeas * sind(azMeas);
        yMeas = rMeas * cosd(azMeas);
        detX(end+1) = xMeas; %#ok<AGROW>
        detY(end+1) = yMeas; %#ok<AGROW>
        
        sigmaR  = 25;
        sigmaAz = deg2rad(1.2);
        R_cov = diag([(sigmaR*sind(azMeas))^2 + (rMeas*cosd(azMeas)*sigmaAz)^2 + 20^2, ...
                      (sigmaR*cosd(azMeas))^2 + (rMeas*sind(azMeas)*sigmaAz)^2 + 20^2, ...
                      50^2]);
        
        detections{end+1} = objectDetection(simTime, [xMeas; yMeas; 0], ...
            'MeasurementNoise', R_cov); %#ok<SAGROW>
    end
    
    % --- Step D: Update 2D Multi-Target GNN Tracker ---
    if isLocked(tracker) || ~isempty(detections)
        confirmedTracks = tracker(detections, simTime);
    else
        confirmedTracks = objectTrack.empty;
    end
    
    % --- Step E: Update Live Ground Radar PPI Display ---
    sweepAngle = deg2rad(90 - 60*sin(2*pi*cpi/24));
    set(hSweep, 'XData', [0 maxRangeKm*cos(sweepAngle)], 'YData', [0 maxRangeKm*sin(sweepAngle)]);
    
    if ~isempty(detX)
        set(hBlips, 'XData', detX/1e3, 'YData', detY/1e3);
        trailX = [trailX, detX/1e3]; %#ok<AGROW>
        trailY = [trailY, detY/1e3]; %#ok<AGROW>
        if numel(trailX) > 80
            trailX(1:end-80) = [];
            trailY(1:end-80) = [];
        end
        set(hTrail, 'XData', trailX, 'YData', trailY);
    else
        set(hBlips, 'XData', nan, 'YData', nan);
    end
    
    delete(hLabels);
    hLabels = gobjects(0);
    if ~isempty(confirmedTracks)
        tx  = arrayfun(@(t) t.State(1)/1e3, confirmedTracks);
        tvx = arrayfun(@(t) t.State(2)/1e3, confirmedTracks);
        ty  = arrayfun(@(t) t.State(3)/1e3, confirmedTracks);
        tvy = arrayfun(@(t) t.State(4)/1e3, confirmedTracks);
        
        set(hTracks, 'XData', tx, 'YData', ty);
        set(hVelVec, 'XData', tx, 'YData', ty, 'UData', tvx*3, 'VData', tvy*3);
        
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
    
    set(hTitle, 'String', sprintf('GROUND SURVEILLANCE RADAR  |  t = %.2f s  |  ACTIVE TRACKS: %d', ...
        simTime, numel(confirmedTracks)));
    drawnow limitrate;
end