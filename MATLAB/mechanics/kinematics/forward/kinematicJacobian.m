function J = kinematicJacobian(geom, x)
    % dq/dx at one pose, closed form from differentiating the leg closure (see deriveForwardKinematics)
    %   geom    robot.geom
    %   x       6 x 1 pose from home (m, rad)
    %   J       6 x 6, row i = [u_i', (rho_i x u_i)'*E] / (u_i . dh_i/dq_i)
    %#codegen
    q = inverseKinematics(geom, x);
    [R, E] = xyzRotation(x(4:6));
    rho = (R*geom.platformPoints.').';
    ez = repmat([0 0 1], 6, 1);
    h = geom.r*(cos(q).*geom.crankDirections + sin(q).*ez);
    hq = geom.r*(-sin(q).*geom.crankDirections + cos(q).*ez);
    u = (x(1:3) + geom.home).' + rho - geom.base - h;
    J = [u, cross(rho, u, 2)*E]./sum(u.*hq, 2);
end
