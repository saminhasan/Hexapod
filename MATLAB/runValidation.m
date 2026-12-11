% runValidation.m: did the hexapod run true?
% For every logged run in validation/hexapodRuns.csv: the measured crank angles against the played qRef; the platform
% pose, velocity and acceleration they give (forward kinematics) against the reference; and the torso IMU those
% angles predict against the one the manikin measured. One summary row per run; figures in output/results/validation/
clc; close all; clear all; %#ok<CLALL>
startup
logs = fullfile(getenv('USERPROFILE'), 'OneDrive', 'Desktop', 'oct 6', 'raw', 'TeensyFirmwire', 'logs');
captures = fullfile(getenv('USERPROFILE'), 'OneDrive', 'Desktop', 'oct 6', 'raw', 'CaptureU');  % the manikin's IMU
showRun = "X-2";        % the run whose platform and motor figures are drawn
cutoffHz = 100;         % low pass on both IMUs (Hz)
pad = 30;               % s of held pose either side of a PLAY, so the IMU capture window is covered

robot = hexapodRobot();
root = fileparts(mfilename('fullpath'));
runs = readtable(fullfile(root, 'validation', 'hexapodRuns.csv'), 'TextType', 'string');
outDir = fullfile(root, 'output', 'results', 'validation');
if ~isfolder(outDir), mkdir(outDir); end
[Fq, Fm, Fp] = deal(cell(height(runs), 1));
summary = table();
for i = 1:height(runs)
    qRef = readmatrix(fullfile(root, 'output', 'references', runs.reference(i), runs.reference(i) + "_qRef.csv"));
    nRows = size(qRef, 1);
    if i == 1 || runs.reference(i) ~= runs.reference(i-1), xRef = forwardKinematics(robot.geom, qRef, zeros(1, 6)); end
    hexapodRun = readHexapodRun(robot, readHexapodLog(fullfile(logs, runs.session(i) + ".jsonl")), runs.play(i), qRef);
    M = hexapodRun.motor;
    loopRow = mod(M.row, nRows) + 1;
    reference = struct('t', M.t, 'x', xRef(loopRow,:), 'q', qRef(loopRow,:));   % the file, looped as played
    cmp = compareToReference(hexapodRun.platform, reference);

    % torso IMU: predicted from the measured angles (pose held either side), lined up with the capture
    n = pad*robot.fs;
    predicted = poseToImu(robot, (-n:numel(M.t)+n-1).'/robot.fs, ...
        [repmat(hexapodRun.platform.x(1,:), n, 1); hexapodRun.platform.x; repmat(hexapodRun.platform.x(end,:), n, 1)]);
    capture = dir(fullfile(captures, '**', runs.imuCapture(i) + "_" + runs.imuSensor(i) + "_*_aligned.csv"));
    L = alignImu(predicted, readImuCsv(fullfile(capture(1).folder, capture(1).name)), cutoffHz);
    fig = plotImuComparison(L, sprintf('Torso IMU %s | measured vs predicted from the measured crank angles | capture offset %.3f s', ...
        runs.run(i), L.offset), {'measured', 'predicted'});
    exportgraphics(fig, fullfile(outDir, "imu_" + runs.run(i) + ".png"));
    close(fig);
    if runs.run(i) == showRun
        plotPlatformInfo(hexapodRun, reference, robot);
        plotMotorInfo(hexapodRun, reference, robot);
    end

    k = L.t >= 0 & L.t*robot.fs <= M.row(end);          % the PLAY only, not the held pose either side
    Fq{i} = foldLoops(M.row, M.q, nRows);
    Fm{i} = foldLoops(L.t(k)*robot.fs, L.measured(k,:), nRows);
    Fp{i} = foldLoops(L.t(k)*robot.fs, L.predicted(k,:), nRows);
    summary = [summary; table(runs.run(i), runs.condition(i), size(Fq{i}, 3), hexapodRun.commandError, ...
        mean(rad2deg(rms(M.q - M.qCmd))), 1000*cmp.delay, mean(cmp.rms.position), mean(cmp.rms.angle), ...
        mean(cmp.rms.velocity), mean(cmp.rms.acceleration), L.offset, L.r, mean(L.rmse(1:3)), mean(L.rmse(4:6)), ...
        'VariableNames', {'run', 'condition', 'loops', 'commandError_deg', 'tracking_deg', 'delay_ms', ...
        'position_mm', 'angle_deg', 'velocity_mps', 'acceleration_mps2', 'imuStart_s', 'r', 'imuRmseAcc', ...
        'imuRmseGyro'})]; %#ok<AGROW>
end
summary = splitvars(summary, 'r', 'NewVariableNames', "r_" + ["ax" "ay" "az" "wx" "wy" "wz"]);

% every loop of every run on the loop clock
tLoop = (0:nRows-1)'/robot.fs;
Y = cat(3, Fq{:});
condition = repelem(runs.condition, cellfun(@(F) size(F, 3), Fq));
Ymean = mean(Y, 3);
lag = estimateDelay(tLoop, Ymean, tLoop, qRef, 0.05);
summary.deviation_deg = cellfun(@(F) rad2deg(rms(F - Ymean, 'all')), Fq);     % each run from the all-run mean
motors = "motor " + (1:6);
figures = {
    plotLoopFolds(tLoop, rad2deg(Y), condition, {rad2deg(qRef), 'k--', 'reference'; rad2deg(Ymean), 'k-', 'mean'}, ...
        sprintf('Crank angles, every loop | the mean lags the reference by %.1f ms', 1000*lag), motors, 'deg'), 'motor_fold'
    plotLoopFolds(tLoop, rad2deg(Y - qRef), condition, {}, sprintf('Crank tracking error (measured - reference), every loop | rms %.2f deg', ...
        rms(rad2deg(Y - qRef), 'all')), motors, 'deg'), 'motor_tracking'};
order = [1 4 2 5 3 6];                                  % tiles fill row-wise: force left, rate right
Am = cat(3, Fm{:}); Ap = cat(3, Fp{:});
channels = {'a_x (up)', 'a_y', 'a_z (out)', '\omega_x (up)', '\omega_y', '\omega_z (out)'};
units = {'m/s^2', 'm/s^2', 'm/s^2', 'deg/s', 'deg/s', 'deg/s'};
figures(end+1,:) = {plotLoopFolds(tLoop, Am(:,order,:), repelem(runs.condition, cellfun(@(F) size(F, 3), Fm)), ...
    {mean(Am(:,order,:), 3), 'k-', 'measured mean'; mean(Ap(:,order,:), 3), 'r--', 'predicted mean'}, ...
    sprintf('Torso IMU, every loop | %d Hz low pass, angles %d Hz', cutoffHz, 30), channels(order), units(order)), 'imu_fold'};
for j = 1:size(figures, 1), exportgraphics(figures{j,1}, fullfile(outDir, figures{j,2} + ".png")); end
writetable(summary, fullfile(outDir, 'summary.csv'));
disp(summary);
