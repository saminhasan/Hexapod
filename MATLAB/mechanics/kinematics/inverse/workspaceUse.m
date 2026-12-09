function [use, reach, rodEnd] = workspaceUse(robot, x)
    % how close platform poses are to the hexapod's limits, worst leg per pose
    %   x       N x 6 poses from home (m, rad)
    %   reach   N x 1 leg reach, see inverseKinematics (limit robot.joint.reachLimit)
    %   rodEnd  N x 1 rod-end tilt on its ball screw (deg, limit robot.joint.sphericalLimitDeg); the rod spins
    %           freely, so it's taken at the spin where the worse of its two ends is best
    %   use     N x 1 the worse of the two as a fraction of its limit (1 = at a limit)
    geom = robot.geom;
    n = size(x, 1);
    [q, ~, reach, P] = inverseKinematics(geom, x);
    d = geom.crankDirections.';
    tip = geom.base.' + geom.r*(reshape(cos(q).', 1, 6, n).*d + reshape(sin(q).', 1, 6, n).*[0; 0; 1]);
    rod = (P - tip)/geom.rodLength;

    % how square each screw sits to the rod (A, B) and the twist between the two screws (phi), from home
    [A, B, phi] = screwsAcrossRod(rod, repmat(robot.joint.crankScrews.', 1, 1, n), ...
        pagemtimes(xyzRotation(x(:,4:6)), robot.joint.platformScrews.'));
    [~, ~, phi0] = screwsAcrossRod((geom.platformJoints - geom.crankTip).'/geom.rodLength, ...
        robot.joint.crankScrews.', robot.joint.platformScrews.');
    phi = phi - phi0;
    % the larger of the two cosines peaks at one end's own best spin or where both are equal
    sp = cat(3, zeros(size(phi)), phi, atan((A - B.*cos(phi))./(B.*sin(phi))), atan(-(A + B.*cos(phi))./(B.*sin(phi))));
    sp(isnan(sp)) = 0;
    best = max(min(A.*abs(cos(sp)), B.*abs(cos(sp - phi))), [], 3);
    rodEnd = max(acosd(min(best, 1)), [], 1).';
    use = max(reach/robot.joint.reachLimit, rodEnd/robot.joint.sphericalLimitDeg);
end

function [A, B, phi] = screwsAcrossRod(rod, crankScrew, platformScrew)
    % the two ball screws seen along the rod (3 x 6 x N unit vectors): A, B how square each is to the rod
    % (1 = square), phi the twist from the crank screw to the platform screw about the rod; all 6 x N
    b1 = crankScrew - sum(crankScrew.*rod, 1).*rod;
    A = vecnorm(b1, 2, 1);
    b1 = b1./A;
    b2 = cross(rod, b1, 1);
    a = platformScrew - sum(platformScrew.*rod, 1).*rod;
    B = vecnorm(a, 2, 1);
    phi = atan2(sum(a.*b2, 1), sum(a.*b1, 1));
    A = reshape(A, 6, []);
    B = reshape(B, 6, []);
    phi = reshape(phi, 6, []);
end
