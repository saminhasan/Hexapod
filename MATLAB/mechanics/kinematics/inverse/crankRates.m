function [qd, qdd, u, D] = crankRates(geom, x, xd, xdd)
    % crank speed and acceleration from platform motion, through the leg closure (see deriveInverseDynamics)
    %   x, xd, xdd  N x 6 pose from home, its rate and acceleration (m, rad, Euler rates)
    %   qd, qdd     N x 6 crank speed (rad/s) and acceleration (rad/s^2)
    %   u           3 x 6 x N unit rod vectors, crank tip -> platform joint
    %   D           6 x N crank leverage along its rod, u'*dh/dq (0 = singular)
    n = size(x, 1);
    q = inverseKinematics(geom, x);
    [w, a] = angularRates(x, xd, xdd);
    omega = reshape(w.', 3, 1, n);
    alpha = reshape(a.', 3, 1, n);
    rho = pagemtimes(xyzRotation(x(:,4:6)), geom.platformPoints.');    % platform joints about the origin
    e = geom.crankDirections.';
    cq = reshape(cos(q).', 1, 6, n); sq = reshape(sin(q).', 1, 6, n);
    h = geom.r*(cq.*e + sq.*[0; 0; 1]);                                 % crank pivot -> tip
    hq = geom.r*(-sq.*e + cq.*[0; 0; 1]);                               % dh/dq
    rod = reshape(x(:,1:3).' + geom.home, 3, 1, n) + rho - geom.base.' - h;
    len = vecnorm(rod, 2, 1);
    u = rod./len;
    D = reshape(sum(u.*hq, 1), 6, n);
    vp = reshape(xd(:,1:3).', 3, 1, n) + cross(repmat(omega, 1, 6), rho, 1);
    ap = reshape(xdd(:,1:3).', 3, 1, n) + cross(repmat(alpha, 1, 6), rho, 1) ...
        + cross(repmat(omega, 1, 6), cross(repmat(omega, 1, 6), rho, 1), 1);
    qd = reshape(sum(u.*vp, 1), 6, n)./D;
    rel = vp - hq.*reshape(qd, 1, 6, n);
    qdd = (reshape(sum(u.*ap, 1), 6, n) + reshape(sum(u.*h, 1), 6, n).*qd.^2 + reshape(sum(rel.^2, 1)./len, 6, n))./D;
    qd = qd.';
    qdd = qdd.';
end
