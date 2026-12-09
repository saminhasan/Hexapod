function bounds = boundsCheck(robot, ref)
    % does the reference stay inside the hexapod's limits? Prints one row per limit: worst value, when (s into the
    % source motion), allowed, verdict. Speed and torque need every pose in reach (clipped angles jump)
    %   ref             referenceTrajectory
    %   bounds.limits   table: name, worst, at, allowed, pass
    %   bounds.pass     every limit passed
    [~, reach, rodEnd] = workspaceUse(robot, ref.x);
    name = ["leg reach (1 = straight)"; "rod-end tilt (deg)"; "crank speed (rad/s)"; "crank torque peak (N m)"; ...
        "crank torque rms (N m)"; "file length (rows)"];
    allowed = [robot.joint.reachLimit; robot.joint.sphericalLimitDeg; robot.motor.maxSpeed; ...
        robot.motor.peakTorque; robot.motor.ratedTorque; robot.firmware.maxRows];
    [worst, k] = deal(nan(6, 1));
    [worst(1), k(1)] = max(reach);
    [worst(2), k(2)] = max(rodEnd);
    if all(ref.reachable)
        [worst(3), k(3)] = max(max(abs(ref.qd), [], 2));
        bodies = bodyModels(robot);
        tau = inverseDynamics(robot, bodies(1), ref.t, ref.x).tau;      % cad body
        [worst(4), k(4)] = max(max(abs(tau), [], 2));
        worst(5) = max(rms(tau));
    end
    worst(6) = numel(ref.t);
    at = nan(6, 1);
    at(~isnan(k)) = ref.sourceTime(k(~isnan(k)));
    pass = worst <= allowed;
    bounds.limits = table(name, worst, at, allowed, pass);
    bounds.pass = all(pass);

    fprintf('\n%s against the hexapod''s limits\n', ref.source);
    fprintf('  %-26s %10s %10s %10s\n', '', 'worst', 'at (s)', 'allowed');
    for i = 1:6
        verdict = "ok";
        if isnan(worst(i)), verdict = "not worked out: a pose is out of reach";
        elseif ~pass(i), verdict = "FAIL"; end
        when = "";
        if ~isnan(at(i)), when = sprintf('%.2f', at(i)); end
        fprintf('  %-26s %10.4g %10s %10.4g   %s\n', name(i), worst(i), when, allowed(i), verdict);
    end
    if ~all(ref.reachable)
        fprintf('  %d rows out of reach, the first at %.2f s\n', nnz(~ref.reachable), ref.sourceTime(find(~ref.reachable, 1)));
    end
end
