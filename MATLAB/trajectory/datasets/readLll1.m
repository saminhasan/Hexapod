function motion = readLll1(recording)
    % sternum motion of one LLL dataset 1 trial (multiplanar movements, confidential). The participant's Calibration
    % trial, standing still before the bend, gives the upright posture (the sensor wasn't moved between trials);
    % the gyro bias is the trial's own, it differs by 1-2 deg/s between trials
    %   recording   '<participant>/<trial>', e.g. 'KHLN_34D/Run', 'EELM_36C/Goblet Squat'
    %   motion      [t x y z Rx Ry Rz] at 1 kHz (s, m, rad), see imuToPose
    parts = split(string(recording), '/');
    root = datasetFolder('lll1');
    imu = readImuCsv(trialFile(root, parts(1), parts(2)));
    calibration = readImuCsv(trialFile(root, parts(1), "Calibration"));
    upright = calibration.t > 0.5 & calibration.t < standingUntil(parts(1));
    motion = imuToPose(imu, mean(calibration.f(upright,:)), gyroBias(imu));
end

function file = trialFile(root, participant, trial)
    csv = dir(fullfile(root, participant, trial, '*.csv'));
    assert(isscalar(csv), 'readLll1:File', 'expected one csv in %s/%s', participant, trial);
    file = fullfile(csv.folder, csv.name);
end

function t = standingUntil(participant)
    % end of the still standing at the start of each participant's Calibration trial (s)
    switch participant
        case "EELM_36C", t = 11;
        case "KHLN_34D", t = 4.5;
        otherwise, error('readLll1:Participant', 'no calibration window for %s', participant);
    end
end

function bias = gyroBias(imu)
    % mean rate over the stillest 1 s of the trial (preferring its first 60 s) when the gyro is steady there
    % (sd < 1 deg/s), else over the whole trial, which assumes no net turn
    fs = round(1/median(diff(imu.t)));
    gyroSd = rad2deg(max(movstd(imu.w, fs), [], 2));
    accSd = movstd(vecnorm(imu.f, 2, 2), fs);
    quiet = gyroSd < 3 & accSd < 0.15;
    quiet([1:ceil(fs/2), end-ceil(fs/2)+1:end]) = false;
    if any(quiet & imu.t - imu.t(1) <= 60), quiet = quiet & imu.t - imu.t(1) <= 60; end
    score = gyroSd + 10*accSd;
    score(~quiet) = inf;
    [best, i] = min(score);
    if isfinite(best) && gyroSd(i) < 1
        bias = mean(imu.w(max(i - floor(fs/2), 1):min(i + floor(fs/2), end),:));
    else
        bias = mean(imu.w);
    end
end
