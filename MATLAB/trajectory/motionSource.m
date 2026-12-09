function src = motionSource(robot, source, cycles)
    % the motion to play, by name: the one list of every designed motion and dataset
    %   source  designed: 'sine', 'running', 'camera', 'cameraRunningZ' (camera with the running bounce),
    %           'steps', 'motorSteps'
    %           recorded: 'ubc/<file>', 'lll1/<participant>/<trial>', 'lll2/<recording folder>',
    %           e.g. 'ubc/Aug28_10_run', 'lll1/KHLN_34D/Run', 'lll2/IMU_Lateral_Throw_34D'
    %   cycles  repeats of a designed motion; not used by recordings or motorSteps
    %   src     body            [t x y z Rx Ry Rz] of one body point at 1 kHz (s, m, rad); empty for motorSteps
    %           bodyToPlatform  platform origin from that point, body axes (m)
    %           recorded        true for a recording: its mean position and slow drift aren't known
    %           joints          [t q1..q6] (s, rad), motorSteps only
    src = struct('body', [], 'bodyToPlatform', robot.torsoOffset, 'recorded', false, 'joints', []);
    parts = split(string(source), '/');
    switch parts(1)
        case 'sine',            src.body = sineMotion(cycles);
        case 'running',         src.body = runningMotion(cycles);
        case 'camera',          src.body = readCameraCapture(cycles);
        case 'cameraRunningZ',  src.body = readCameraCapture(cycles);
                                src.body(:,4) = runningBounce(src.body(:,1), 3/8, 0.0640);
        case 'steps',           src.body = stepMotion(cycles);
        case 'motorSteps',      src.joints = motorStepTest();
        case 'ubc',             src.body = readUbc(parts(2));
        case 'lll1',            src.body = readLll1(join(parts(2:end), '/'));
        case 'lll2',            src.body = readLll2(parts(2));
        otherwise
            error('motionSource:Unknown', ['unknown source "%s": sine, running, camera, cameraRunningZ, steps, ' ...
                'motorSteps, ubc/..., lll1/..., lll2/...'], source);
    end
    if ismember(parts(1), ["ubc" "lll1" "lll2"])     % recorded on the sternum, which sits here on the manikin
        src.bodyToPlatform = -robot.imu.position;
        src.recorded = true;
    end
end
