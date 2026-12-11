function run = readSimulation(simOut, robot)
    % one Simscape run in the same shape as readHexapodRun, so the comparison and plots take either
    %   simOut          sim output of any of the five models (motorData, platform_pose; the cad ones also torso_imu)
    %   run.motor       t, q, qd, qdd, tau (N x 6, crank side: rad, rad/s, rad/s^2, N m)
    %   run.platform    t, x pose from home (N x 6, m, rad), world-frame v, a (gravity out), w, alpha (N x 3)
    %   run.imu         what the manikin's IMU reads: t, f (m/s^2), w (rad/s), its own axes
    [t, m] = getSimSignal(simOut, 'motorData', 24);     % per motor: q qd qdd tau
    run.motor = struct('t', t, 'q', m(:,1:4:21), 'qd', m(:,2:4:22), 'qdd', m(:,3:4:23), 'tau', m(:,4:4:24));
    [t, p] = getSimSignal(simOut, 'platform_pose', 19); % quaternion, w, alpha, p, v, a (+g on z)
    x = [p(:,11:13) - robot.geom.home.', unwrap(quat2eul(p(:,1:4), 'XYZ'), [], 1)];
    run.platform = struct('t', t, 'x', x, 'v', p(:,14:16), 'a', p(:,17:19) - [0 0 robot.g], 'w', p(:,5:7), ...
        'alpha', p(:,8:10));
    if ismember('torso_imu', simOut.who)                % the CAD models' own IMU; its logger adds +g on world z
        [t, d] = getSimSignal(simOut, 'torso_imu', 19);
        toImu = pagetranspose(quat2rotm(d(:,1:4)));     % world -> IMU
        run.imu = struct('t', t, 'f', squeeze(pagemtimes(toImu, permute(d(:,17:19), [2 3 1]))).', ...
            'w', squeeze(pagemtimes(toImu, permute(d(:,5:7), [2 3 1]))).');
    else                                                % the lumped models have none: what their platform motion gives
        P = run.platform;
        run.imu = poseToImu(robot, t, x, struct('linearVelocity', P.v, 'linearAcceleration', P.a, ...
            'angularVelocity', P.w, 'angularAcceleration', P.alpha));
    end
end
