function [M, bias, diagnostics] = crankDynamics(dyn, x, q, qd)
    % crank-space dynamics at one instant, Newton-Euler: tau = M*qdd + bias (crank side)
    %   dyn     crankDynamicsModel
    %   x       6 x 1 platform pose from home (m, rad)
    %   q, qd   6 x 1 crank angles and speeds, same instant as x
    %   M       6 x 6 mass matrix, reflected rotors included
    %   bias    6 x 1 torque at zero crank acceleration: velocity terms, gravity, viscous friction (N m)
    %   diagnostics.closureResidual (m), .reciprocalCondition of the rod matrix
    %#codegen
    x = x(:); q = q(:); qd = qd(:);
    assert(numel(x) == 6 && numel(q) == 6 && numel(qd) == 6);
    assert(all(isfinite(x)) && all(isfinite(q)) && all(isfinite(qd)));
    geom = dyn.geom;
    R = xyzRotation(x(4:6));
    rho = (R*geom.platformPoints.').';
    ez = repmat([0 0 1], 6, 1);
    h = geom.r*(cos(q).*geom.crankDirections + sin(q).*ez);
    hq = geom.r*(-sin(q).*geom.crankDirections + cos(q).*ez);
    rod = (x(1:3) + geom.home).' + rho - geom.base - h;
    lengths = sqrt(sum(rod.^2, 2));
    assert(all(lengths > 0));
    u = rod./lengths;
    A = [u, cross(rho, u, 2)];          % rods carry motion one way and force the other: A*twist = D*qd, A'*f = wrench
    D = sum(u.*hq, 2);
    diagnostics.closureResidual = max(abs(lengths - geom.rodLength));
    diagnostics.reciprocalCondition = rcond(A);
    assert(diagnostics.reciprocalCondition > 1e-10 && all(abs(D) > 1e-9*geom.r));

    % crank speeds -> platform [origin velocity; angular velocity]
    W = A\diag(D);
    twist = W*qd;
    omega = twist(4:6);
    rc = R*dyn.upperCOM;
    Iworld = R*dyn.upperInertia*R.';
    Jc = [eye(3), -skew3(rc)];
    Jw = [zeros(3), eye(3)];
    M = diag(dyn.jointJ) + W.'*(dyn.upperMass*(Jc.'*Jc) + Jw.'*Iworld*Jw)*W;
    M = (M + M.')/2;

    % at zero crank acceleration the platform still accelerates (the legs swing), keep that part
    omegaRows = repmat(omega.', 6, 1);
    pointVelocity = twist(1:3).' + cross(omegaRows, rho, 2);
    relativeVelocity = pointVelocity - hq.*qd;
    gamma = sum(u.*cross(omegaRows, cross(omegaRows, rho, 2), 2), 2) + sum(u.*h, 2).*qd.^2 ...
        + sum(relativeVelocity.^2, 2)./lengths;
    accelerationBias = -(A\gamma);
    alphaBias = accelerationBias(4:6);
    comAccBias = accelerationBias(1:3) + cross(alphaBias, rc) + cross(omega, cross(omega, rc));
    force = dyn.upperMass*(comAccBias - dyn.gravity);
    moment = Iworld*alphaBias + cross(omega, Iworld*omega) + cross(rc, force);
    rodForces = A.'\[force; moment];
    bias = D.*rodForces - dyn.gravityMassRadius.*(hq*dyn.gravity) + dyn.viscousFriction.*qd;
end
