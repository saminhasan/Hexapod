function L = compareImu(simulated, ref)
    % the manikin's IMU in a simulation against the person's IMU the motion came from: both in the manikin IMU's
    % axes, while the motion plays at full size (without the ease in and out), after taking out one common delay
    %   simulated   run.imu of readSimulation
    %   ref         referenceTrajectory of a motion that came from an IMU (ref.imu)
    %   L           for plotImuComparison, as alignImu: t, predicted (simulation), measured (the person), N x 6
    %               [f (m/s^2) w (deg/s)], r and rmse per channel, offset = the simulation's lag (s)
    [t, k] = unique(simulated.t);
    y = interp1(t, [simulated.f(k,:), rad2deg(simulated.w(k,:))], ref.t, 'linear', 'extrap');
    recorded = [ref.imu.f, rad2deg(ref.imu.w)];
    k = ref.t > ref.rampTime & ref.t < ref.t(end) - ref.rampTime;
    [L.offset, ~, shifted] = estimateDelay(ref.t(k), y(k,:), ref.t, recorded, 0.05);
    L.t = ref.t(k);
    L.predicted = y(k,:);
    L.measured = shifted;
    L.r = diag(corr(L.predicted, L.measured)).';
    L.rmse = rms(L.predicted - L.measured);
end
