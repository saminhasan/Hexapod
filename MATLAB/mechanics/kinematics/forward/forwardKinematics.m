function [x, info] = forwardKinematics(geom, q, x0, tol, maxIter)
    % platform poses for rows of crank angles, each row started from the previous answer so it never jumps branch
    %   geom    robot.geom
    %   q       N x 6 crank angles (rad)
    %   x0      1 x 6 known starting pose (zeros(1, 6) = home)
    %   x       N x 6 poses from home (m, rad)
    %   info    per row: iter, residual (rad), rcond of the Jacobian
    if nargin < 4 || isempty(tol), tol = 1e-12; end
    if nargin < 5 || isempty(maxIter), maxIter = 20; end
    n = size(q, 1);
    x = zeros(n, 6);
    info = struct('iter', zeros(n, 1), 'residual', zeros(n, 1), 'rcond', zeros(n, 1));
    xk = x0(:);
    for k = 1:n
        [xk, info.iter(k), info.residual(k), ok] = forwardKinematicsStep(geom, q(k,:), xk, tol, maxIter);
        if ~ok, error('forwardKinematics:Unreachable', 'pose left the workspace at row %d', k); end
        x(k,:) = xk.';
        if nargout > 1, info.rcond(k) = rcond(kinematicJacobian(geom, xk)); end
    end
end
