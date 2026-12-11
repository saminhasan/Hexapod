function [t, pose, stages, acc, bodyRate] = runPoseExemplar(person, stage)
% RUNPOSEEXEMPLAR  Computes the sternum pose during walking and running from the IMU recordings.
%   [t, pose, stages] = runPoseExemplar(person, stage)
%
%   Inputs
%     person   "BNBY" (default) or "RLJM"
%     stage    "walk", "run 1" (default), "run 2", "run 3" or "run 4". The runs are numbered in order of
%              time; the step rate increases from run 1 to run 4.
%
%   Outputs
%     t        time from the start of the recording (s), sampled at 1000 Hz, within the selected stage
%     pose     N-by-6 matrix [x y z roll pitch yaw], in metres and degrees
%     stages   table of the detected stages: start (s), stop (s) and step rate (steps per minute)
%     acc, bodyRate   acceleration (m/s^2) and angular velocity (rad/s) in body axes for the same time
%              vector; used by compareAngles.m
%
%   Axes: x forward, y left, z up. Positive roll is a lean to the right, positive pitch is a forward
%   lean, and positive yaw is a rotation to the left.
%   Zero: roll and pitch are relative to upright standing; x, y, z and yaw are relative to their mean
%   over the stage.
%
%   Without input arguments, the default values are used. Without output arguments, only the figure is
%   drawn. The procedure is documented in notes.md; the step numbers below match that document.
%
%   Requirements: MATLAB R2025a or newer, Signal Processing Toolbox, and Navigation Toolbox (or Sensor
%   Fusion and Tracking Toolbox).

people = ["BNBY", "RLJM"];
if nargin < 1, person = people(1); end
if nargin < 2, stage = "run 1"; end

here = string(fileparts(mfilename('fullpath')));
switch person
    case "BNBY"
        runFile = here + "\IMU_Running_34C_4p5m_energy\VO2-BNBY-34C-ENERGY-incremental-1_STERNUM.csv";
    case "RLJM"
        runFile = here + "\IMU_Running_36D_4ms_energy\VO2-RLJM-ENERGY-incremental-1_STERNUM.csv";
    otherwise
        error('person must be "BNBY" or "RLJM"');
end

% 1. Data import. Both recordings start with quiet standing; the interval 5-45 s is used as static reference.
run = readImu(runFile);
run = run(run(:,1) > 2, :);                   % the first 1.6 s of the RLJM file are invalid
standing = run(run(:,1) > 5 & run(:,1) < 45, :);

fs = 1000;                                    % output sampling rate (Hz)
fsRaw = 1600;                                 % sensor sampling rate (Hz)
g = 9.80665;                                  % gravitational acceleration (m/s^2)

% 2. Preprocessing: zero-phase low-pass filter at 100 Hz, then cubic spline resampling to 1000 Hz
jitter = zeroPhase(4, 100, fsRaw, 'low');
t = (run(1,1) : 1/fs : run(end,1))';
clean = interp1(run(:,1), jitter(run(:,2:7)), t, 'spline');

% 3. Static reference: gyroscope bias and vertical direction from the 3 s of standing with the least motion
[~, mid] = min(max(movstd(standing(:,5:7), 3*fsRaw, 'Endpoints', 'fill'), [], 2));
standing = standing(mid - 1.5*fsRaw : mid + 1.5*fsRaw - 1, :);
gyroZero = mean(standing(:,5:7));
up = mean(standing(:,2:4));
up = up/norm(up);

% 4. Rotation from sensor axes to body axes (x forward, y left, z up)
forward = [0 0 1] - up(3)*up;                 % the sensor z axis points out of the chest
forward = forward/norm(forward);
R = [forward; cross(up, forward); up];
acc = clean(:,1:3)*R';                        % m/s^2
bodyRate = deg2rad(clean(:,4:6) - gyroZero)*R';   % rad/s

% 5. Orientation from the angular velocity only. Accurate over short times, but subject to slow drift.
qGyro = chainRotations(bodyRate, fs);

% 6. Drift correction: averaged over several strides, the measured acceleration equals gravity and must
%    therefore be vertical
average = zeroPhase(2, 0.15, fs, 'low');      % averaging time of approximately 7 s
gravity = average(rotatepoint(qGyro, acc));
q = levelTo(gravity./vecnorm(gravity, 2, 2)).*qGyro;
angles = eulerd(q, 'ZXY', 'frame');           % rotation order: yaw, roll, pitch
roll = angles(:,2);
pitch = angles(:,3);

% 7. Yaw: conversion of body rates to yaw rate, integration, and high-pass filtering at 0.35 Hz.
%    Gravity contains no information about yaw.
integrate = @(x) filter([1 1]/(2*fs), [1 -1], x, -x(1,:)/(2*fs));   % trapezoidal rule
removeDrift = zeroPhase(2, 0.35, fs, 'high');
upInBody = rotateframe(q, repmat([0 0 1], numel(t), 1));
yawRate = rad2deg(sum(bodyRate.*upInBody, 2)) - gradient(pitch, 1/fs).*sind(roll);
yaw = removeDrift(detrend(integrate(yawRate)));

% 8. Position: gravity is subtracted and the acceleration is integrated twice. The high-pass filter is
%    applied before the first integration and after each integration.
q = quaternion([yaw roll pitch], 'eulerd', 'ZXY', 'frame');
accMotion = rotatepoint(q, acc) - [0 0 g];
velocity = removeDrift(integrate(removeDrift(accMotion)));
position = removeDrift(integrate(velocity));

% 9. Detection of the calm, walking and running stages
[stages, stepTime, stepRate] = findStages(accMotion(:,3), vecnorm(acc, 2, 2)/g, t, fs);
disp(person);
disp(stages);
chosen = find(stages.stage == stage & stages.stage ~= "calm");
if isempty(chosen), error('%s has no walking or running stage called "%s"', person, stage); end

% 10. Centring: x, y, z and yaw are expressed relative to their mean over each stage. Roll and pitch are
%     left unchanged, so the forward lean is preserved.
pose = [position roll pitch yaw];
for k = find(stages.stage ~= "calm")'
    in = t >= stages.start(k) & t <= stages.stop(k);
    pose(in,[1 2 3 6]) = pose(in,[1 2 3 6]) - mean(pose(in,[1 2 3 6]));
end

% 11. Figure of the complete recording. Yellow band: returned stage. Grey bands: other detected stages.
fig = figure('Name', person, 'Position', [100 80 1200 750]);
theme(fig, 'light');
tabs = uitabgroup(fig);
ax = plotTab(tabs, "Acceleration", stages, chosen, t, clean(:,1:3), ...
    ["Up-down (m/s²)", "Side-to-side (m/s²)", "Forward-back (m/s²)"], run(:,1), run(:,2:4));
ax = [ax plotTab(tabs, "Orientation", stages, chosen, t, pose(:,4:6), ...
    ["Roll (°), + leans right", "Pitch (°), + leans forward", "Yaw (°), + turns left"])];
ax = [ax plotTab(tabs, "Position", stages, chosen, t, 100*pose(:,1:3), ["x forward (cm)", "y left (cm)", "z up (cm)"])];
ax = [ax plotTab(tabs, "Stages", stages, chosen, stepTime, stepRate, "Step rate (steps per minute)")];
linkaxes(ax, 'x');                            % the time axes of all tabs are linked
xlim(ax(1), t([1 end]));

% 12. Selection of the requested stage for the outputs
in = t >= stages.start(chosen) & t <= stages.stop(chosen);
t = t(in);
pose = pose(in,:);
acc = acc(in,:);
bodyRate = bodyRate(in,:);
if nargout == 0, clear t pose stages acc bodyRate, end     % suppresses printing when no output is requested
end


function q = chainRotations(bodyRate, fs)
% Integrates the body-frame angular velocity to orientation by successive quaternion products.
% Body rates are not equal to roll, pitch and yaw rates and cannot be integrated separately.
step = compact(quaternion((bodyRate(1:end-1,:) + bodyRate(2:end,:))/(2*fs), 'rotvec'));
Q = zeros(size(bodyRate, 1), 4);
Q(1,:) = [1 0 0 0];
for k = 2:size(Q, 1)
    Q(k,:) = multiply(Q(k-1,:), step(k-1,:));
end
q = normalize(quaternion(Q));
end

function q = levelTo(gravity)
% Returns the slowly varying rotation that aligns the averaged gravity direction with the vertical.
Q = zeros(size(gravity, 1), 4);
c = [1 0 0 0];
for k = 1:size(Q, 1)
    v = multiply(multiply(c, [0 gravity(k,:)]), [c(1) -c(2:4)]);   % gravity direction after the previous correction
    c = multiply([1+v(4) v(3) -v(2) 0], c);                        % smallest rotation to the vertical
    c = c/norm(c);
    Q(k,:) = c;
end
q = quaternion(Q);
end

function c = multiply(a, b)
% Quaternion product, written out explicitly for speed
c = [a(1)*b(1) - a(2)*b(2) - a(3)*b(3) - a(4)*b(4), ...
     a(1)*b(2) + a(2)*b(1) + a(3)*b(4) - a(4)*b(3), ...
     a(1)*b(3) - a(2)*b(4) + a(3)*b(1) + a(4)*b(2), ...
     a(1)*b(4) + a(2)*b(3) - a(3)*b(2) + a(4)*b(1)];
end

function [stages, stepTime, stepRate] = findStages(accUp, accTotal, t, fs)
% Detects the stages from the vertical acceleration without gravity, accUp (m/s^2), and the magnitude of
% the measured acceleration, accTotal (g).

% Calm: until the standard deviation of the acceleration magnitude over 2 s first exceeds 0.7 m/s^2
varies = movstd(accTotal*9.80665, 2*fs) > 0.7;
stages = {"calm", t(1), t(find(varies, 1)), NaN};

% Steps: peaks of the vertical acceleration after low-pass filtering at 5 Hz
smooth = zeroPhase(4, 5, fs, 'low');
[~, peaks] = findpeaks(smooth(accUp), t, 'MinPeakHeight', 2, 'MinPeakDistance', 0.25);
stepTime = peaks(2:end);
stepRate = 60./movmedian(diff(peaks), 9);

% Running contains a flight phase in every step, during which the measured acceleration approaches 0 g.
% Walking contains no flight phase.
stepNo = discretize(t, peaks);
inStep = ~isnan(stepNo);
lowest = accumarray(stepNo(inStep), accTotal(inStep), [], @min);
isRun = movmedian(lowest, 9) < 0.25;

% Walking and running segments are subdivided where the mean step rate changes
edges = [1; find(diff(isRun) ~= 0) + 1; numel(isRun) + 1];
runs = 0;
for k = 1:numel(edges) - 1
    part = edges(k) : edges(k+1) - 1;
    if numel(part) < 60, continue, end        % fewer than 60 steps: not considered steady
    change = findchangepts(stepRate(part), 'Statistic', 'mean', 'MinDistance', 60, 'MinThreshold', 4000);
    cuts = [1; change(:); numel(part) + 1];
    for j = 1:numel(cuts) - 1
        steps = part(cuts(j) : cuts(j+1) - 1);
        if isRun(steps(1))
            runs = runs + 1;
            name = "run " + runs;
        else
            name = "walk";
        end
        stages(end+1,:) = {name, stepTime(steps(1)) + 5, stepTime(steps(end)) - 5, median(stepRate(steps))}; %#ok<AGROW>
    end                                       % 5 s are excluded at each end (transition between stages)
end
stages = cell2table(stages, 'VariableNames', ["stage", "start", "stop", "stepsPerMinute"]);
end

function M = readImu(file)
% Reads time (s), acceleration (m/s^2) and angular velocity (deg/s), i.e. the first 7 columns
opts = detectImportOptions(file, 'VariableNamingRule', 'preserve');
opts.SelectedVariableNames = ["time_s", "ax_m/s/s", "ay_m/s/s", "az_m/s/s", "gx_deg/s", "gy_deg/s", "gz_deg/s"];
M = readmatrix(file, opts);
end

function filt = zeroPhase(order, cutoff, fs, type)
% Returns a Butterworth filter applied forwards and backwards (no phase delay)
[b, a] = butter(order, cutoff/(fs/2), type, "ctf");
filt = @(x) filtfilt(b, a, x, "ctf");
end

function ax = plotTab(tabs, name, stages, chosen, t, Y, labels, tRaw, Yraw)
% Creates one tab with one plot per column of Y. The raw signal, if provided, is drawn in grey.
layout = tiledlayout(uitab(tabs, 'Title', name), size(Y, 2), 1, 'TileSpacing', 'compact');
title(layout, name);
subtitle(layout, "Yellow: returned stage (" + stages.stage(chosen) + ").   Grey: other detected stages.   White: excluded intervals.");
xlabel(layout, "Time (s)");
others = setdiff(1:height(stages), chosen);
for k = size(Y, 2):-1:1
    ax(k) = nexttile(layout, k);
    hold(ax(k), 'on');
    grid(ax(k), 'on');
    xregion(ax(k), stages.start(others), stages.stop(others), 'FaceColor', [0.5 0.5 0.5], 'FaceAlpha', 0.18);
    xregion(ax(k), stages.start(chosen), stages.stop(chosen), 'FaceColor', '#f2a600', 'FaceAlpha', 0.3);
    if nargin > 7
        hRaw = plot(ax(k), tRaw, Yraw(:,k), 'Color', [0.6 0.6 0.6], 'LineWidth', 2.5);
    end
    h = plot(ax(k), t, Y(:,k), 'Color', '#257de0');
    ylabel(ax(k), labels(k));
end
top = ylim(ax(1));
text(ax(1), (stages.start + stages.stop)/2, repmat(top(2), height(stages), 1), stages.stage, ...
    'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom');
if nargin > 7
    legend(ax(1), [hRaw h], ["Raw, 1600 Hz", "Filtered and resampled, 1000 Hz"], 'Location', 'northwest');
end
end
