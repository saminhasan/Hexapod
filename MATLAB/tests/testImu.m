function tests = testImu
    % known answers for the IMU code: a platform motion -> what the torso IMU reads (poseToImu) -> imuToPose +
    % placePlatform -> the platform motion again; and poseToImu against cadPosition's own torso IMU. Hard case on
    % purpose: 15 deg lean, +-32 deg yaw, pitch ripple in step with the bounce
    tests = functiontests(localfunctions);
end

function setupOnce(testCase)
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup.m'));
    robot = hexapodRobot();
    x = runningMotion(360);                                 % 120 s of running at 3 steps/s
    x(:,5) = 2.5*x(:,5);
    x(:,6) = deg2rad(15) + 2*(x(:,6) - deg2rad(10));
    x(:,7) = 4*x(:,7);
    testCase.TestData.robot = robot;
    testCase.TestData.motion = taperTrajectory(x, 3, 3);    % eases in from home over 3 s
end

function testSessionWithStanding(testCase)
    % 60 s standing, then the run: angles relative to standing, so the lean comes back as it was
    robot = testCase.TestData.robot;
    m = testCase.TestData.motion;
    x = [(0:60e3-1).'/1e3, zeros(60e3, 6); m(:,1) + 60, m(:,2:7)];
    platform = recovered(robot, imuToPose(poseToImu(robot, x(:,1), x(:,2:7)), [5 50], [5 50]));
    [eRms, eMeanPitch] = compare(platform, x, x(:,1) > 70 & x(:,1) < x(end,1) - 10);
    fprintf('with standing: error rms x y z [%s] mm, Rx Ry Rz [%s] deg, mean pitch %+.2f deg\n', ...
        sprintf('%.2f ', 1000*eRms(1:3)), sprintf('%.2f ', rad2deg(eRms(4:6))), rad2deg(eMeanPitch));
    verifyLessThan(testCase, eRms(1:3), 2e-3);
    verifyLessThan(testCase, eRms(4:6), deg2rad(0.5));
    verifyLessThan(testCase, abs(eMeanPitch), deg2rad(0.3));
end

function testShortClip(testCase)
    % like the stairs and throws: 1 s upright, then 8 s of motion, no gyro bias known
    robot = testCase.TestData.robot;
    m = testCase.TestData.motion;
    clip = m(m(:,1) >= 50 & m(:,1) < 58,:);
    clip(:,1) = clip(:,1) - clip(1,1);
    clip = taperTrajectory(clip, 1, 1);
    x = [(0:999).'/1e3, zeros(1000, 6); clip(:,1) + 1, clip(:,2:7)];
    platform = recovered(robot, imuToPose(poseToImu(robot, x(:,1), x(:,2:7)), [0.1 0.9]));
    eRms = compare(platform, x, x(:,1) > 1.5 & x(:,1) < x(end,1) - 1.5);
    fprintf('9 s clip: error rms x y z [%s] mm, Rx Ry Rz [%s] deg\n', ...
        sprintf('%.2f ', 1000*eRms(1:3)), sprintf('%.2f ', rad2deg(eRms(4:6))));
    verifyLessThan(testCase, eRms(1:3), 4e-3);
    verifyLessThan(testCase, eRms(4:6), deg2rad(1));
end

function testPoseToImuMatchesCad(testCase)
    % poseToImu on the platform motion cadPosition actually made (its logged rates; it smooths the reference a little)
    % against its own torso_imu logger: checks the IMU mount in hexapodRobot against the CAD
    robot = testCase.TestData.robot;
    ref = referenceTrajectory(robot, 'running', 6);
    out = sim(Simulink.SimulationInput('cadPosition').setVariable('robot', robot).setVariable('ref', ref) ...
        .setModelParameter('SimMechanicsOpenEditorOnUpdate', 'off'));
    P = readSimulation(out, robot).platform;
    [t, k] = unique(P.t, 'stable');
    kin = struct('linearVelocity', P.v(k,:), 'linearAcceleration', P.a(k,:), 'angularVelocity', P.w(k,:), ...
        'angularAcceleration', P.alpha(k,:));
    predicted = poseToImu(robot, t, P.x(k,:), kin);
    [tImu, d] = getSimSignal(out, 'torso_imu', 19);
    [~, k] = unique(tImu, 'stable');
    toImu = pagetranspose(quat2rotm(d(k,1:4)));                     % world -> IMU
    f = squeeze(pagemtimes(toImu, permute(d(k,17:19), [2 3 1]))).'; % the logger adds +g on world z
    w = squeeze(pagemtimes(toImu, permute(d(k,5:7), [2 3 1]))).';
    ef = predicted.f - f;
    ew = predicted.w - w;
    fprintf('poseToImu vs cadPosition torso_imu: rms force error %.4f m/s^2 of %.2f, rate %.4f deg/s of %.1f\n', ...
        rms(ef, 'all'), rms(f - mean(f), 'all'), rad2deg(rms(ew, 'all')), rad2deg(rms(w, 'all')));
    verifyLessThan(testCase, rms(ef, 'all'), 0.01*rms(f - mean(f), 'all'));
    verifyLessThan(testCase, rms(ew, 'all'), 0.01*rms(w, 'all'));
end

function platform = recovered(robot, sternum)
    % the recording path of referenceTrajectory: sternum motion -> platform origin, drift out, mean moved
    platform = placePlatform(robot, struct('body', sternum, 'bodyToPlatform', -robot.imu.position, 'recorded', true));
end

function [eRms, eMeanPitch] = compare(platform, x, k)
    % rms error over rows k after dropping what can't be recovered: translation below 0.5 Hz and its mean
    % (placePlatform picks that), mean heading
    [b, a] = butter(2, 0.5/500, 'high');
    truth = [filtfilt(b, a, x(:,2:4)), x(:,5:7)];
    got = platform(:,2:7);
    got(:,[1:3 6]) = got(:,[1:3 6]) - mean(got(k,[1:3 6])) + mean(truth(k,[1:3 6]));
    e = got(k,:) - truth(k,:);
    eRms = rms(e);
    eMeanPitch = mean(e(:,5));
end
