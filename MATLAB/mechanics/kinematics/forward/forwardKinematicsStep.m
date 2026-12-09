function [x, iter, res, ok] = forwardKinematicsStep(geom, q, x, tol, maxIter)
    % platform pose from one set of crank angles: Newton on the inverse kinematics from a nearby pose
    %   geom        robot.geom
    %   q           6 crank angles (rad)
    %   x           6 x 1 starting pose from home, e.g. the last answer (m, rad); returns the solved pose
    %   iter, res   iterations used, final max angle error (rad)
    %   ok          false if a leg left the workspace on the way
    %#codegen
    if nargin < 4, tol = 1e-12; end
    if nargin < 5, maxIter = 8; end
    x = x(:);
    J = kinematicJacobian(geom, x);
    prev = inf;
    ok = true;
    res = inf;
    for iter = 1:maxIter
        [qx, okNow] = inverseKinematics(geom, x);
        ok = ok && okNow;
        e = q(:) - qx;
        res = max(abs(e));
        if res < tol, break, end
        if res > 0.1*prev, J = kinematicJacobian(geom, x); end   % new Jacobian only when progress stalls
        prev = res;
        x = x + J\e;
    end
end
