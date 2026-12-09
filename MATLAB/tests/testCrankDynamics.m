function tests = testCrankDynamics
    % crankDynamics (one instant) against both trajectory methods, energy, symmetry, friction, computed torque
    tests = functiontests(localfunctions);
end

function setupOnce(~)
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup.m'));
end

function testMovingTorqueAndEnergy(testCase)
    robot = hexapodRobot();
    bodies = bodyModels(robot);
    t = (0:0.01:0.4).';
    x = [0.006*sin(5*t), 0.005*cos(4*t), 0.007*sin(6*t), 0.05*sin(4*t), 0.04*cos(3*t), 0.035*sin(5*t)];
    for j = 1:numel(bodies)
        body = bodies(j);                           % uneven masses, moved COM, friction
        body.rodMass = body.rodMass*(0.8:0.08:1.2).';
        body.torsoCOM = body.torsoCOM + [0.012; -0.008; 0];
        body.viscousFriction = (0.01:0.01:0.06).';
        dyn = crankDynamicsModel(robot, body);
        ne = inverseDynamics(robot, body, t, x);
        la = inverseDynamicsLagrange(robot, body, t, x);
        for k = 1:numel(t)
            qd = ne.qd(k,:).';
            [M, bias, diagnostics] = crankDynamics(dyn, x(k,:).', ne.q(k,:).', qd);
            tau = M*ne.qdd(k,:).' + bias;
            verifyEqual(testCase, tau, la.tau(k,:).', 'AbsTol', 1e-7);
            verifyEqual(testCase, 0.5*qd.'*M*qd, ne.kineticEnergy(k), 'AbsTol', 1e-12);
            verifyEqual(testCase, M, M.', 'AbsTol', 1e-14);
            verifyGreaterThan(testCase, min(eig(M)), 0);
            verifyLessThan(testCase, diagnostics.closureResidual, 1e-12);
        end
    end
end

function testViscousBiasAndComputedTorque(testCase)
    robot = hexapodRobot();
    bodies = bodyModels(robot);
    dyn = crankDynamicsModel(robot, bodies(2));
    x = [0.003; -0.004; 0.005; 0.04; -0.03; 0.02];
    q = inverseKinematics(robot.geom, x);
    qd = [0.1; -0.2; 0.3; -0.4; 0.5; -0.6];
    [M, bias] = crankDynamics(dyn, x, q, qd);
    dyn.viscousFriction = (0.01:0.01:0.06).';
    [Mf, biasF] = crankDynamics(dyn, x, q, qd);
    verifyEqual(testCase, Mf, M, 'AbsTol', 0);
    verifyEqual(testCase, biasF - bias, dyn.viscousFriction.*qd, 'AbsTol', 1e-14);
    qRef = q + 0.01; qdRef = qd + 0.03; qddRef = ones(6, 1)*0.4;
    [tau, tauMotor] = computedTorqueLaw(dyn, x, q, qd, qRef, qdRef, qddRef, 8, 0.8);
    verifyEqual(testCase, Mf\(tau - biasF), qddRef + 2*0.8*8*(qdRef - qd) + 8^2*(qRef - q), 'AbsTol', 1e-12);
    verifyEqual(testCase, tauMotor, tau/dyn.gearRatio, 'AbsTol', 0);
end
