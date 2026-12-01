%% Ground-Based Phased Array Radar Tracking 2 Air Targets (Baseline - No Jamming)
% Uses Phased Array System Toolbox & Radar Toolbox
clear; clc; close all;

%% 1. Radar System Parameters
fc          = 3e9;              % S-band ground surveillance radar (3 GHz)
c           = physconst('LightSpeed');
lambda      = c / fc;
fs          = 10e6;             % 10 MHz sampling rate (15 m range resolution)
prf         = 10e3;             % 10 kHz PRF (15 km unambiguous range)
pulseWidth  = 10e-6;            % 10 us pulse width
sweepBW     = 8e6;              % 8 MHz LFM chirp bandwidth
numPulses   = 64;               % Pulses per CPI
cpiTime     = numPulses / prf;  % 6.4 ms per CPI
numCPIs     = 60;               % Total radar scans
scanPeriod  = 0.25;             % 0.25 s per scan (15 s total scenario)
azGrid      = -60:2:60;         % Azimuth search sector (-60 to +60 deg)

%% 2. Phased Array, Tx/Rx Hardware & Propagation Channel
% 8-element Uniform Linear Array (ULA) for azimuth angle estimation
numElements = 8;
rxArray = phased.ULA( ...
    'NumElements', numElements, ...
    'ElementSpacing', lambda / 2, ...
    'Element', phased.IsotropicAntennaElement('FrequencyRange', [2e9 4e9]));

% Waveform generator (pulse-by-pulse for easy waveform diversity later)
waveform = phased.LinearFMWaveform( ...
    'SampleRate', fs, ...
    'PulseWidth', pulseWidth, ...
    'PRF', prf, ...
    'SweepBandwidth', sweepBW, ...
    'SweepDirection', 'Up', ...
    'OutputFormat', 'Pulses', ...
    'NumPulses', 1);

transmitter = phased.Transmitter('PeakPower', 150e3, 'Gain', 32);

% Single transmit radiator (broad sector illumination) & array collector
txElement = phased.IsotropicAntennaElement('FrequencyRange', [2e9 4e9]);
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
reset(waveform); % Reset internal waveform state before main loop

numPulseSamples = round(pulseWidth * fs);
pulseSlice      = refPulse(1:numPulseSamples);

% Upsample by 16x for smooth, non-aliased plotting (does not affect main sim fs)
osFactor   = 16;
fsPlot     = fs * osFactor;
pulseDense = resample(pulseSlice, osFactor, 1);
tPulse_us  = (0:length(pulseDense)-1) / fsPlot * 1e6;

figure('Name', 'Transmitted LFM Chirp Waveform (Static)', 'Position', [860 460 620 420]);

% Top: Smooth time-domain In-Phase (I) chirp pulse
subplot(2, 1, 1);
plot(tPulse_us, real(pulseDense), 'b-', 'LineWidth', 1.1);
grid on;
xlabel('Time (\mus)');
ylabel('Amplitude (V)');
title(sprintf('Transmitted LFM Pulse (PW = %.0f \\mus, BW = %.1f MHz)', pulseWidth*1e6, sweepBW/1e6));
xlim([0 pulseWidth*1e6]);

% Bottom: Time-Frequency Spectrogram showing the linear upward chirp sweep
subplot(2, 1, 2);
spectrogram(pulseDense, 128, 120, 512, fsPlot, 'centered', 'yaxis');
ylim([-sweepBW/1e6, sweepBW/1e6]); % Zoom cleanly onto the +/- 4 MHz chirp sweep
title('Chirp Time-Frequency Sweep');

%% 3. Ground Radar & Two Air Targets (Target 2 = Future Jammer Aircraft)
radarPlat = phased.Platform('InitialPosition', [0; 0; 0], 'Velocity', [0; 0; 0]);

% Coordinates: X = East (cross-range), Y = North (down-range), Z = Altitude (m)
% Target 1: Strike aircraft inbound from NW
% Target 2: Escort jammer aircraft screening from NE
targetPlats = phased.Platform( ...
    'InitialPosition', [-3200,  2800; ...   % X (m)
                         8500,  7200; ...   % Y (m)
                         2000,  2500], ...  % Z altitude (m)
    'Velocity',        [  140,  -160; ...   % Vx (m/s)
                         -190,   -80; ...   % Vy (m/s)
                            0,     0]);     % Vz (m/s)

targets = phased.RadarTarget( ...
    'MeanRCS', [12, 18], ...    % RCS in m^2
    'OperatingFrequency', fc);

%% 4. Beamformer, Range-Doppler Processor, 2D CFAR & 2D GNN Tracker
beamformer = phased.PhaseShiftBeamformer( ...
    'SensorArray', rxArray, ...
    'OperatingFrequency', fc, ...
    'DirectionSource', 'Input port', ...
    'WeightsOutputPort', false);

rdResp = phased.RangeDopplerResponse( ...
    'RangeMethod', 'Matched filter', ...
    'PropagationSpeed', c, ...
    'SampleRate', fs, ...
    'DopplerFFTLengthSource', 'Property', ...
    'DopplerFFTLength', 64, ...
    'DopplerOutput', 'Speed', ...
    'OperatingFrequency', fc);

cfar2D = phased.CFARDetector2D( ...
    'GuardBandSize', [2 2], ...
    'TrainingBandSize', [6 5], ...
    'ProbabilityFalseAlarm', 1e-6);

tracker = trackerGNN( ...
    'FilterInitializationFcn', @initcvekf, ...
    'AssignmentThreshold', 45, ...
    'ConfirmationThreshold', [2 3], ...
    'DeletionThreshold', [5 5]);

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

% Draw range rings & azimuth grid lines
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

% Dynamic graphics handles
hSweep   = plot(ax, [0 0], [0 maxRangeKm], '-', 'Color', [0.2 1 0.2], 'LineWidth', 2);
hTrail   = plot(ax, nan, nan, '.', 'Color', [0 0.55 0.2], 'MarkerSize', 6);
hBlips   = plot(ax, nan, nan, 's', 'MarkerSize', 7, 'MarkerEdgeColor', [0 1 0], 'MarkerFaceColor', [0 0.4 0]);
hTracks  = plot(ax, nan, nan, 'o', 'MarkerSize', 13, 'LineWidth', 2, 'Color', [0 1 1]);
hVelVec  = quiver(ax, nan, nan, nan, nan, 0, 'Color', [0 1 1], 'LineWidth', 1.5, 'MaxHeadSize', 0.5);
hJamLine = plot(ax, nan, nan, '--', 'Color', [1 0.25 0.25], 'LineWidth', 1.8); % Ready for jammer strobe!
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
        
        [~, tgtAng] = rangeangle(tgtPos, radarPos);
        
        % Radiate -> 2-Way Channel -> Reflect -> Collect on 8-Element ULA
        radSig  = radiator(txSig, tgtAng);
        propSig = channel(radSig, radarPos, tgtPos, radarVel, tgtVel);
        reflSig = targets(propSig);
        colSig  = collector(reflSig, tgtAng); % [samplesPerPulse x numElements]
        
        % --- HOOK FOR JAMMER AIRCRAFT (TARGET 2) ---
        % Later: inject barrage noise or DRFM false targets arriving from tgtAng(:,2)!
        jammerSig = complex(zeros(size(colSig)));
        
        rxCubeArray(:, m, :) = receiver(colSig + jammerSig);
    end
    
    % --- Step B: Digital Beamforming Across Azimuth Grid ---
    % Form Range-Azimuth power map to locate target bearings
    mfCoeff = getMatchedFilter(waveform);
    numAz = length(azGrid);
    raPower = zeros(samplesPerPulse, numAz);
    
    % Beamform and matched-filter first pulse (or coherent sum) across azimuths
    pulse0 = squeeze(rxCubeArray(:, 1, :)); % [samples x elements]
    for a = 1:numAz
        bfSig = beamformer(pulse0, [azGrid(a); 0]);
        mfOut = filter(mfCoeff, 1, bfSig);
        raPower(:, a) = abs(mfOut).^2;
    end
    
    % --- Step C: 2D CFAR Detection in Range-Azimuth Space ---
    guard = cfar2D.GuardBandSize;
    train = cfar2D.TrainingBandSize;
    mR = guard(1) + train(1);
    mA = guard(2) + train(2);
    
    % Limit range search to 0.5 km .. maxRangeKm
    rangeAxis = (0:samplesPerPulse-1)' * (c / (2 * fs));
    minRIdx = max(mR + 1, find(rangeAxis >= 500, 1));
    maxRIdx = min(size(raPower, 1) - mR, find(rangeAxis <= maxRangeKm*1e3, 1, 'last'));
    
    [rIdx, aIdx] = meshgrid(minRIdx:maxRIdx, (mA+1):(numAz-mA));
    cutIdx = [rIdx(:)'; aIdx(:)'];
    
    detMask  = cfar2D(raPower, cutIdx);
    detCells = cutIdx(:, detMask);
    
    % Cluster local peaks & convert (Range, Azimuth) -> 2D Cartesian (X, Y)
    detections = {};
    detX = []; detY = [];
    if ~isempty(detCells)
        for d = 1:size(detCells, 2)
            rr = detCells(1, d);
            aa = detCells(2, d);
            patch = raPower(rr-1:rr+1, aa-1:aa+1);
            if raPower(rr, aa) == max(patch(:))
                rMeas  = rangeAxis(rr);
                azMeas = azGrid(aa); % Deg clockwise from North (+Y)
                
                % Convert radar polar (R, az) to Cartesian (X=East, Y=North)
                xMeas = rMeas * sind(azMeas);
                yMeas = rMeas * cosd(azMeas);
                detX(end+1) = xMeas; %#ok<AGROW>
                detY(end+1) = yMeas; %#ok<AGROW>
                
                % Measurement noise covariance in Cartesian coordinates
                sigmaR  = 25;
                sigmaAz = deg2rad(1.5);
                R_cov = diag([(sigmaR*sind(azMeas))^2 + (rMeas*cosd(azMeas)*sigmaAz)^2 + 20^2, ...
                              (sigmaR*cosd(azMeas))^2 + (rMeas*sind(azMeas)*sigmaAz)^2 + 20^2, ...
                              50^2]);
                
                detections{end+1} = objectDetection(simTime, [xMeas; yMeas; 0], ...
                    'MeasurementNoise', R_cov); %#ok<SAGROW>
            end
        end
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
        % 3-second velocity prediction leader lines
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