function run = readSimulation(simOut, robot)
    % one Simscape run in the same shape as readHexapodRun, so the comparison and plots take either
    %   simOut          sim output of any of the five models (motorData, platform_pose)
    %   run.motor       t, q, qd, qdd, tau (N x 6, crank side: rad, rad/s, rad/s^2, N m)
    %   run.platform    t, x pose from home (N x 6, m, rad), world-frame v, a (gravity out), w, alpha (N x 3)
    [t, m] = getSimSignal(simOut, 'motorData', 24);     % per motor: q qd qdd tau
    run.motor = struct('t', t, 'q', m(:,1:4:21), 'qd', m(:,2:4:22), 'qdd', m(:,3:4:23), 'tau', m(:,4:4:24));
    [t, p] = getSimSignal(simOut, 'platform_pose', 19); % quaternion, w, alpha, p, v, a (+g on z)
    x = [p(:,11:13) - robot.geom.home.', unwrap(quat2eul(p(:,1:4), 'XYZ'), [], 1)];
    run.platform = struct('t', t, 'x', x, 'v', p(:,14:16), 'a', p(:,17:19) - [0 0 robot.g], 'w', p(:,5:7), ...
        'alpha', p(:,8:10));
end
