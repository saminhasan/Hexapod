function ref = referenceTrajectory(robot, source, cycles, piece)
    % what the hexapod plays: source motion -> platform -> eased in and out over 1 s -> crank angles (qRef)
    %   source, cycles      see motionSource
    %   piece               [start stop], the seconds of the source to play, on its own clock; [] all of it (default)
    %   ref.t, ref.x        time (s), platform pose from home (N x 6, m, rad)
    %   ref.q, .qd, .qdd    crank angles, speeds, accelerations (N x 6, rad, rad/s, rad/s^2)
    %   ref.reachable       N x 1, every leg closes (inverseKinematics clips the others)
    %   ref.imu             the person's IMU for the same instants, in the manikin IMU's axes: t (s), f (m/s^2), w (rad/s);
    %                       [] for a motion that didn't come from one
    %   kept for the plots and the bounds check: body (as given), platform (moved, centred), warped,
    %   sourceTime (source time each row plays), centerOffset, bodyToPlatform, rampTime
    if nargin < 3, cycles = []; end
    if nargin < 4, piece = []; end
    rampTime = 1;
    src = motionSource(robot, source, cycles);
    if ~isempty(piece)
        assert(piece(1) >= src.body(1,1) && piece(2) <= src.body(end,1), 'referenceTrajectory:Piece', ...
            '%s runs from %.1f to %.1f s', source, src.body(1,1), src.body(end,1));
        keep = src.body(:,1) >= piece(1) & src.body(:,1) <= piece(2);
        src.body = src.body(keep,:);
        if ~isempty(src.imu), src.imu = src.imu(keep,:); end
    end
    ref.piece = piece;
    ref.recorded = src.recorded;
    ref.source = string(source);
    ref.cycles = cycles;
    if src.recorded || ~isempty(src.joints), ref.cycles = []; end
    ref.rampTime = rampTime;
    ref.body = src.body;
    ref.bodyToPlatform = src.bodyToPlatform;
    ref.imu = [];
    if isempty(src.joints)
        [ref.platform, ref.centerOffset] = placePlatform(robot, src);
        [ref.warped, warp] = warpTrajectoryClock(ref.platform, rampTime, rampTime, 'spline');
        tapered = taperTrajectory(ref.warped, rampTime, rampTime);
        ref.sourceTime = ref.platform(1,1) + warp.srcTime;
        ref.t = tapered(:,1) - tapered(1,1);
        ref.x = tapered(:,2:7);
        if ~isempty(src.imu)
            played = interp1(src.body(:,1), src.imu, ref.sourceTime, 'linear', 'extrap');
            ref.imu = struct('t', ref.t, 'f', played(:,1:3)*robot.imu.axes, 'w', played(:,4:6)*robot.imu.axes);
        end
        [ref.q, ref.reachable] = inverseKinematics(robot.geom, ref.x);
        [xd, xdd] = poseRates(ref.t, ref.x);
        [ref.qd, ref.qdd] = crankRates(robot.geom, ref.x, xd, xdd);
    else                                            % motor test: angles given, pose from forward kinematics
        ref.t = src.joints(:,1);
        ref.q = src.joints(:,2:7);
        ref.x = forwardKinematics(robot.geom, ref.q, zeros(1, 6));
        ref.reachable = true(size(ref.t));
        ref.platform = [ref.t, ref.x];
        ref.centerOffset = zeros(1, 3);
        ref.warped = ref.platform;
        ref.sourceTime = ref.t;
        [ref.qd, ref.qdd] = timeDerivative(ref.t, ref.q);
    end
end
