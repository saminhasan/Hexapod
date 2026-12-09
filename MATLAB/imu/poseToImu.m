function imu = poseToImu(robot, t, x, kinematics)
    % what the torso IMU reads when the platform moves through x (manikin rigid on the platform)
    %   t, x        N x 1 times (s), N x 6 platform poses from home (m, rad)
    %   kinematics  optional measured world-frame rates, see poseRates; without it the pose is differentiated
    %   imu         t, f specific force (N x 3, m/s^2), w rate (N x 3, rad/s), in the IMU's axes (robot.imu.axes)
    if nargin < 4, kinematics = []; end
    n = numel(t);
    [xd, xdd] = poseRates(t, x, kinematics);
    [w, alpha] = angularRates(x, xd, xdd);
    w = reshape(w.', 3, 1, n);                                      % world axes
    alpha = reshape(alpha.', 3, 1, n);
    R = xyzRotation(x(:,4:6));
    r = pagemtimes(R, robot.imu.position);                          % IMU from the platform origin, world axes
    a = reshape(xdd(:,1:3).', 3, 1, n) + cross(alpha, r, 1) + cross(w, cross(w, r, 1), 1);
    toImu = pagemtimes(robot.imu.axes.', pagetranspose(R));         % world -> IMU axes
    f = pagemtimes(toImu, a + [0; 0; robot.g]);
    w = pagemtimes(toImu, w);
    imu = struct('t', t(:), 'f', reshape(f, 3, n).', 'w', reshape(w, 3, n).');
end
