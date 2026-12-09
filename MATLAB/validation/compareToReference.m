function cmp = compareToReference(platform, ref)
    % a run's platform motion against the reference, after taking out one common delay
    %   platform    run.platform from readSimulation or readHexapodRun: t, x, v, a, w, alpha
    %   ref         referenceTrajectory (or t, x of a played qRef)
    %   cmp.delay           s the run lags the reference (one lag for all axes); cmp.delayAxis per axis
    %   cmp.ref             the reference on the run's clock, shifted by the delay: x, v, a, w, alpha
    %   cmp.rms             rms error: position (mm), angle (deg), velocity (m/s), acceleration (m/s^2),
    %                       angular velocity (deg/s), angular acceleration (deg/s^2), each 1 x 3
    t = platform.t;
    xr = ref.x;
    xr(:,4:6) = unwrap(xr(:,4:6), [], 1);
    [cmp.delay, cmp.delayAxis] = estimateDelay(t, platform.x, ref.t, xr, 0.05);
    [xd, xdd] = poseRates(ref.t, ref.x);
    [w, alpha] = angularRates(ref.x, xd, xdd);
    shifted = interp1(ref.t, [xr, xd(:,1:3), xdd(:,1:3), w, alpha], min(max(t - cmp.delay, ref.t(1)), ref.t(end)), 'spline');
    cmp.ref = struct('x', shifted(:,1:6), 'v', shifted(:,7:9), 'a', shifted(:,10:12), 'w', shifted(:,13:15), ...
        'alpha', shifted(:,16:18));
    angle = mod(platform.x(:,4:6) - cmp.ref.x(:,4:6) + pi, 2*pi) - pi;
    cmp.rms = struct('position', 1000*rms(platform.x(:,1:3) - cmp.ref.x(:,1:3)), 'angle', rad2deg(rms(angle)), ...
        'velocity', rms(platform.v - cmp.ref.v), 'acceleration', rms(platform.a - cmp.ref.a), ...
        'angularVelocity', rad2deg(rms(platform.w - cmp.ref.w)), 'angularAcceleration', rad2deg(rms(platform.alpha - cmp.ref.alpha)));
end
