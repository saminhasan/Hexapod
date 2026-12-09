function motion = readUbc(recording)
    % motion of the body point the UBC IMU sits on, one running recording (data_mtl: t, a m/s^2, w deg/s, id).
    % Sensor x fore-aft, y side, z up (x and the gyro about z sway at step rate, y at stride rate); assumed: x
    % points forward. No standing period: zero angles are the run's average posture, no gyro bias
    %   recording   file name without .mat, e.g. 'Aug28_10_run', 'Aug28_10_runlong'
    %   motion      [t x y z Rx Ry Rz] at 1 kHz (s, m, rad), see imuToPose
    s = load(fullfile(datasetFolder('ubc'), recording + ".mat"), 'data_mtl');
    d = s.data_mtl;
    imu = struct('t', d(:,1) - d(1,1), 'f', d(:,2:4), 'w', deg2rad(d(:,5:7)));
    motion = imuToPose(imu, [], [], [1 0 0]);
end
