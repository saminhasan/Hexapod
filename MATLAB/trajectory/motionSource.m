function src = motionSource(robot, source, cycles)
    % the motion to play, by name: a designed one, or a file in input/
    %   source  designed: 'sine', 'running', 'steps', 'motorSteps'
    %           recorded: a file name in input/ without .mat (see saveInput)
    %   cycles  repeats of a designed motion; not used by files or motorSteps
    %   src     body            [t x y z Rx Ry Rz] of one body point at 1 kHz (s, m, rad); empty for motorSteps
    %           bodyToPlatform  platform origin from that point, body axes (m); zero for a file, already the platform's
    %           recorded        true for a file: its mean position isn't known
    %           joints          [t q1..q6] (s, rad), motorSteps only
    %           imu             what the person's sensor read on the rows of body, see saveInput; [] if there was none
    src = struct('body', [], 'bodyToPlatform', robot.torsoOffset, 'recorded', false, 'joints', [], 'imu', []);
    switch source
        case 'sine',        src.body = sineMotion(cycles);
        case 'running',     src.body = runningMotion(cycles);
        case 'steps',       src.body = stepMotion(cycles);
        case 'motorSteps',  src.joints = motorStepTest();
        otherwise
            folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'input');
            file = fullfile(folder, source + ".mat");
            assert(isfile(file), 'motionSource:Unknown', 'unknown source "%s". Designed: sine, running, steps, motorSteps. In input/:\n%s', ...
                source, strjoin(erase(string({dir(fullfile(folder, '*.mat')).name}), ".mat"), newline));
            f = load(file);
            assert(isempty(f.imuPosition) || isequal(f.imuPosition, robot.imu.position), 'motionSource:Imu', ...
                '%s was made for another IMU position than hexapodRobot has now, run its makeInputs.m again (%s)', source, f.madeFrom);
            src.body = f.motion;
            src.bodyToPlatform = [0; 0; 0];
            src.recorded = true;
            src.imu = double(f.imu);
    end
end
