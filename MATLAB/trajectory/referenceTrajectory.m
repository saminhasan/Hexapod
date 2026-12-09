function ref = referenceTrajectory(robot, source, cycles)
    % what the hexapod plays: source motion -> platform -> eased in and out over 1 s -> crank angles (qRef)
    %   source, cycles      see motionSource
    %   ref.t, ref.x        time (s), platform pose from home (N x 6, m, rad)
    %   ref.q, .qd, .qdd    crank angles, speeds, accelerations (N x 6, rad, rad/s, rad/s^2)
    %   ref.reachable       N x 1, every leg closes (inverseKinematics clips the others)
    %   kept for the plots and the bounds check: body (as given), platform (moved, centred), warped,
    %   sourceTime (source time each row plays), centerOffset, bodyToPlatform, rampTime
    if nargin < 3, cycles = []; end
    rampTime = 1;
    src = motionSource(robot, source, cycles);
    ref.source = string(source);
    ref.cycles = cycles;
    if src.recorded || ~isempty(src.joints), ref.cycles = []; end
    ref.rampTime = rampTime;
    ref.body = src.body;
    ref.bodyToPlatform = src.bodyToPlatform;
    if isempty(src.joints)
        [ref.platform, ref.centerOffset] = placePlatform(robot, src);
        [ref.warped, warp] = warpTrajectoryClock(ref.platform, rampTime, rampTime, 'spline');
        tapered = taperTrajectory(ref.warped, rampTime, rampTime);
        ref.sourceTime = ref.platform(1,1) + warp.srcTime;
        ref.t = tapered(:,1);
        ref.x = tapered(:,2:7);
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
