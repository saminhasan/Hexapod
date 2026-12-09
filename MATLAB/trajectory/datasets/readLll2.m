function motion = readLll2(recording)
    % sternum motion of one LLL dataset 2 recording (ExemplarBreastTorsoMovements_IMUs, the *STERNUM* csv)
    %   recording   its folder, e.g. 'IMU_Lateral_Throw_34D'
    %   motion      [t x y z Rx Ry Rz] at 1 kHz (s, m, rad), see imuToPose
    csv = dir(fullfile(datasetFolder('lll2'), recording, '*STERNUM*.csv'));
    assert(isscalar(csv), 'readLll2:File', 'expected one *STERNUM*.csv in %s', recording);
    imu = readImuCsv(fullfile(csv.folder, csv.name));
    s = settings(recording);
    junk = imu.t < s.junkUntil;                             % sensor junk at the start, held at the standing values
    standing = imu.t >= s.junkUntil & imu.t < s.junkUntil + 3;
    imu.f(junk,:) = repmat(mean(imu.f(standing,:)), nnz(junk), 1);
    imu.w(junk,:) = repmat(mean(imu.w(standing,:)), nnz(junk), 1);
    keep = imu.t < s.cutAt;                                 % what comes after isn't part of the movement
    imu = struct('t', imu.t(keep), 'f', imu.f(keep,:), 'w', imu.w(keep,:));
    motion = imuToPose(imu, s.level, s.bias);
end

function s = settings(recording)
    % per recording: standing window (zero angles), still window for the gyro bias, junk at the start, cut
    % running: standing to 50 s, still 5..50 s; 36D's first 1.5 s read up to 25 g
    % throws: cut before they bend down ~90 deg and back up after the last throw
    % stairs: short, never still enough for a gyro bias
    t = {
        % recording                     level        bias      junkUntil  cutAt
        'IMU_Running_34C_4p5m_energy',  [5 50],      [5 50],   0,         inf
        'IMU_Running_36D_4ms_energy',   [5 50],      [5 50],   2,         inf
        'IMU_Lateral_Throw_34D',        [0.5 5],     [],       0,         29.8
        'IMU_Lateral_Throw_34DD',       [0.5 4.5],   [],       0,         27.2
        'IMU_Stairs_Down_34D',          [0.2 2.8],   [],       0,         inf
        'IMU_Stairs_Down_34DD',         [0.1 1],     [],       0,         inf
        };
    k = find(strcmp(t(:,1), recording));
    assert(isscalar(k), 'readLll2:Recording', 'no settings for %s, add a row', recording);
    s = cell2struct(t(k,2:end), {'level', 'bias', 'junkUntil', 'cutAt'}, 2);
end
