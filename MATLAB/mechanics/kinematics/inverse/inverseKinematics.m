function [q, ok, reach, P] = inverseKinematics(geom, x)
    % crank angles for platform poses, closed form of the leg closure (see deriveInverseKinematics)
    %   geom    robot.geom
    %   x       N x 6 poses from home [x y z Rx Ry Rz] (m, rad), or one pose as a 6 x 1 column
    %   q       N x 6 crank angles (rad), 6 x 1 for a column pose; a leg that can't close is clipped
    %   ok      N x 1, every leg closes
    %   reach   N x 1, worst leg |G|/sqrt(E^2 + F^2) (1 = crank and rod in line, can't close)
    %   P       3 x 6 x N platform joints, base frame (m)
    %#codegen
    X = reshape(x, [], 6);
    n = size(X, 1);
    P = pagemtimes(xyzRotation(X(:,4:6)), geom.platformPoints.') + reshape(X(:,1:3).' + geom.home, 3, 1, n);
    l = P - geom.base.';                                            % crank pivot -> platform joint
    E = 2*geom.r*reshape(l(3,:,:), 6, n);
    F = 2*geom.r*(geom.crankDirections(:,1).*reshape(l(1,:,:), 6, n) + geom.crankDirections(:,2).*reshape(l(2,:,:), 6, n));
    G = reshape(sum(l.^2, 1), 6, n) - (geom.rodLength^2 - geom.r^2);
    s = G./sqrt(E.^2 + F.^2);
    angles = asin(max(min(s, 1), -1)) - atan2(F, E);                % 6 x N
    if iscolumn(x), q = angles; else, q = angles.'; end
    ok = all(abs(s) <= 1, 1).';
    reach = max(abs(s), [], 1).';
end
