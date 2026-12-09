function tests = testKinematics
    % inverse and forward kinematics: round trips on a reference, cold starts, quantised angles, Jacobian, speed,
    % one pose vs many, rod ends at home
    tests = functiontests(localfunctions);
end

function setupOnce(testCase)
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup.m'));
    testCase.TestData.robot = hexapodRobot();
    testCase.TestData.ref = referenceTrajectory(testCase.TestData.robot, 'running', 30);
end

function testRoundTripWholeTrajectory(testCase)
    % every row of the 11 s file, each started from the previous answer, the first from home
    geom = testCase.TestData.robot.geom; ref = testCase.TestData.ref;
    [x, info] = forwardKinematics(geom, ref.q, zeros(1, 6));
    e = x - ref.x;
    fprintf('round trip: max pose error %.2e m, %.2e rad; iterations %d max, %.2f mean\n', ...
        max(abs(e(:,1:3)), [], 'all'), max(abs(e(:,4:6)), [], 'all'), max(info.iter), mean(info.iter));
    verifyLessThan(testCase, max(abs(e), [], 'all'), 1e-9);
    verifyLessThanOrEqual(testCase, max(info.iter), 6);
end

function testColdStartFromHome(testCase)
    % one-shot solves from home to the 20 most extreme poses
    geom = testCase.TestData.robot.geom; ref = testCase.TestData.ref;
    [~, far] = maxk(vecnorm(ref.x./max(abs(ref.x)), 2, 2), 20);
    for k = far.'
        [x, info] = forwardKinematics(geom, ref.q(k,:), zeros(1, 6));
        verifyLessThan(testCase, max(abs(x - ref.x(k,:))), 1e-9);
        verifyLessThanOrEqual(testCase, info.iter, 10);
    end
end

function testQuantisedAngles(testCase)
    % the hexapod reports angles in 0.022 deg steps: pose error from that alone
    geom = testCase.TestData.robot.geom; ref = testCase.TestData.ref;
    step = 25/65535;
    e = forwardKinematics(geom, round(ref.q/step)*step, zeros(1, 6)) - ref.x;
    fprintf('0.022 deg angle steps -> pose error rms [%s] mm, [%s] deg\n', ...
        sprintf('%.3f ', 1000*rms(e(:,1:3))), sprintf('%.4f ', rad2deg(rms(e(:,4:6)))));
    verifyLessThan(testCase, max(abs(e(:,1:3)), [], 'all'), 1e-3);
    verifyLessThan(testCase, max(abs(e(:,4:6)), [], 'all'), deg2rad(0.1));
end

function testJacobianMatchesDifferences(testCase)
    % closed-form dq/dx against central differences of the inverse kinematics at a tilted pose
    geom = testCase.TestData.robot.geom;
    x = [0.004; -0.007; 0.008; 0.07; -0.06; 0.05];
    h = 1e-7;
    J = zeros(6);
    for j = 1:6
        d = zeros(6, 1); d(j) = h;
        J(:,j) = (inverseKinematics(geom, x + d) - inverseKinematics(geom, x - d))/(2*h);
    end
    verifyLessThan(testCase, max(abs(kinematicJacobian(geom, x) - J), [], 'all'), 1e-6);
end

function testStepMatchesTrajectory(testCase)
    % the one-sample version (used inside lumpedComputedTorque) walks the reference to the same poses
    geom = testCase.TestData.robot.geom; ref = testCase.TestData.ref;
    x = zeros(6, 1); e = 0;
    for k = 1:10:size(ref.q, 1)
        x = forwardKinematicsStep(geom, ref.q(k,:).', x);
        e = max(e, max(abs(x.' - ref.x(k,:))));
    end
    verifyLessThan(testCase, e, 1e-9);
end

function testOnePoseAndManyAgree(testCase)
    % a 6 x 1 pose and the same pose as a row of many give the same angles; rotation as eul2rotm
    geom = testCase.TestData.robot.geom; ref = testCase.TestData.ref;
    rows = 1:997:size(ref.x, 1);
    q = inverseKinematics(geom, ref.x(rows,:));
    for i = 1:numel(rows)
        verifyEqual(testCase, inverseKinematics(geom, ref.x(rows(i),:).'), q(i,:).', 'AbsTol', 1e-15);
    end
    verifyEqual(testCase, xyzRotation(ref.x(rows,4:6)), eul2rotm(ref.x(rows,4:6), 'XYZ'), 'AbsTol', 1e-15);
end

function testCrankRatesMatchDifferences(testCase)
    % crank speed from the leg closure against differencing the angles, on a smooth motion
    robot = testCase.TestData.robot;
    ref = referenceTrajectory(robot, 'sine', 3);
    qd = timeDerivative(ref.t, ref.q);
    verifyLessThan(testCase, max(abs(ref.qd - qd), [], 'all'), 1e-5);
end

function testRodEndsAtHome(testCase)
    % at home every rod end already sits 4.7 deg off square on its screw (CAD), legs far from stretched
    [~, reach, rodEnd] = workspaceUse(testCase.TestData.robot, zeros(1, 6));
    verifyEqual(testCase, rodEnd, 4.70, 'AbsTol', 0.01);
    verifyLessThan(testCase, reach, 0.2);
end

function testSpeed(testCase)
    geom = testCase.TestData.robot.geom; ref = testCase.TestData.ref;
    tic; forwardKinematics(geom, ref.q(1:2000,:), zeros(1, 6)); dt = toc/2000;
    fprintf('forward kinematics %.1f us per sample (MATLAB)\n', 1e6*dt);
    verifyLessThan(testCase, dt, 1e-3);     % keeps up with 1 kHz even in MATLAB
end
