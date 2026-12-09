function run = readHexapodRun(robot, log, play, qRef, cutoffHz)
    % one PLAY of a session log in the same shape as readSimulation: measured crank angles, and the platform pose,
    % velocity and acceleration they give through forward kinematics. Time is the firmware's row clock (one qRef
    % row per 1 kHz tick), free of the USB batching in the PC's arrival stamps
    %   log         readHexapodLog          play    which PLAY of the session (1, 2, ...)
    %   qRef        the played file (N x 6, rad); the firmware loops it
    %   cutoffHz    low pass on the measured angles before forward kinematics (default 30): they are quantised to
    %               0.022 deg, and differentiated twice that noise rises as f^4
    %   run.motor       t, row (qRef row, counting loops), q (measured), qCmd (commanded), qd (rad, rad/s)
    %   run.platform    t, x pose from home (m, rad), world-frame v, a, w, alpha
    %   run.commandError    max |qCmd - qRef| (deg): ~1e-6 (float32) when the firmware played this qRef
    if nargin < 5, cutoffHz = 30; end
    nRows = size(qRef, 1);
    plays = log.commands.t(log.commands.msg == "PLAY");
    stops = log.commands.t(log.commands.msg == "STOP");
    t0 = plays(play);
    fb = log.feedback(log.feedback(:,1) > t0 & log.feedback(:,1) < stops(find(stops > t0, 1)), :);

    [R, V] = deal(cell(1, 3));
    run.commandError = 0;
    for s = 1:3                                         % slave s drives motors 2s-1 (left) and 2s (right)
        k = fb(:,2) == s;
        r = fb(k,9) - 1;                                % the command came from the row before the playhead
        r = r + nRows*cumsum([0; diff(r) < -nRows/2]);  % count the loops
        [r, first] = unique(r);
        v = deg2rad(fb(k, [3 4 6 7]));                  % [uL yL uR yR]
        v = v(first,:);
        R{s} = r(r >= 0);
        V{s} = v(r >= 0,:);
        e = V{s}(:,[1 3]) - qRef(mod(R{s}, nRows) + 1, 2*s-1:2*s);
        run.commandError = max(run.commandError, rad2deg(max(abs(e), [], 'all')));
    end
    row = (0:min(cellfun(@max, R)))';
    [q, qCmd] = deal(zeros(numel(row), 6));
    for s = 1:3
        v = interp1(R{s}, V{s}, row, 'spline');
        qCmd(:,2*s-1:2*s) = v(:,[1 3]);
        q(:,2*s-1:2*s) = v(:,[2 4]);
    end
    t = row/robot.fs;
    [b, a] = butter(4, cutoffHz/(robot.fs/2));
    qSmooth = filtfilt(b, a, q);
    [qd, ~] = timeDerivative(t, qSmooth);
    run.motor = struct('t', t, 'row', row, 'q', q, 'qCmd', qCmd, 'qd', qd);

    x = forwardKinematics(robot.geom, qSmooth, zeros(1, 6));
    [xd, xdd] = poseRates(t, x);
    [w, alpha] = angularRates(x, xd, xdd);
    run.platform = struct('t', t, 'x', x, 'v', xd(:,1:3), 'a', xdd(:,1:3), 'w', w, 'alpha', alpha);
end
