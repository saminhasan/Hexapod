function result = inverseDynamics(robot, body, t, x, kinematics)
    % crank torques along a platform motion: crankDynamics at every row (Newton-Euler, rods as two end masses)
    %   body        one of bodyModels
    %   t, x        N x 1 times (s), N x 6 poses from home (m, rad)
    %   kinematics  optional measured world-frame rates, see poseRates; without it the pose is differentiated
    %   result      t, tau (crank, N m), motorTau (tau/gearRatio), q, qd, qdd, xd, xdd, kineticEnergy (J),
    %               closureResidual (m), reciprocalCondition
    if nargin < 5, kinematics = []; end
    dyn = crankDynamicsModel(robot, body);
    [xd, xdd] = poseRates(t, x, kinematics);
    q = inverseKinematics(robot.geom, x);
    [qd, qdd, ~, D] = crankRates(robot.geom, x, xd, xdd);
    if any(abs(D) < 1e-9*robot.geom.r, 'all')
        error('inverseDynamics:Singular', 'a crank is in line with its rod at row %d', find(any(abs(D) < 1e-9*robot.geom.r, 1), 1));
    end
    n = numel(t);
    [tau, kinetic, closure, rc] = deal(zeros(n, 6), zeros(n, 1), zeros(n, 1), zeros(n, 1));
    for k = 1:n
        [M, bias, diagnostics] = crankDynamics(dyn, x(k,:), q(k,:), qd(k,:));
        tau(k,:) = (M*qdd(k,:).' + bias).';
        kinetic(k) = qd(k,:)*M*qd(k,:).'/2;
        closure(k) = diagnostics.closureResidual;
        rc(k) = diagnostics.reciprocalCondition;
    end
    result = struct('t', t(:), 'tau', tau, 'motorTau', tau/dyn.gearRatio, 'q', q, 'qd', qd, 'qdd', qdd, 'xd', xd, ...
        'xdd', xdd, 'kineticEnergy', kinetic, 'closureResidual', closure, 'reciprocalCondition', rc);
end
