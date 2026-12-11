function bounds = boundsCheck(robot, ref)
    % does the reference stay inside the hexapod's limits? Prints one row per limit: worst value, when (s into the
    % source motion), allowed, verdict. Speed and torque need every pose in reach (clipped angles jump). For a
    % recording that fails, also the longest stretches inside every limit: pick a piece from one
    %   ref             referenceTrajectory
    %   bounds.limits   table: name, worst, at, allowed, pass
    %   bounds.pass     every limit passed
    [use, reach, rodEnd] = workspaceUse(robot, ref.x);
    inside = use <= 1;
    name = ["leg reach (1 = straight)"; "rod-end tilt (deg)"; "crank speed (rad/s)"; "crank torque peak (N m)"; ...
        "crank torque rms (N m)"; "file length (rows)"];
    allowed = [robot.joint.reachLimit; robot.joint.sphericalLimitDeg; robot.motor.maxSpeed; ...
        robot.motor.peakTorque; robot.motor.ratedTorque; robot.firmware.maxRows];
    [worst, k] = deal(nan(6, 1));
    [worst(1), k(1)] = max(reach);
    [worst(2), k(2)] = max(rodEnd);
    if all(ref.reachable)
        speed = max(abs(ref.qd), [], 2);
        [worst(3), k(3)] = max(speed);
        bodies = bodyModels(robot);
        tau = inverseDynamics(robot, bodies(1), ref.t, ref.x).tau;      % cad body
        torque = max(abs(tau), [], 2);
        [worst(4), k(4)] = max(torque);
        worst(5) = max(rms(tau));
        inside = inside & speed <= robot.motor.maxSpeed & torque <= robot.motor.peakTorque;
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
    if ref.recorded && ~bounds.pass
        from = ref.sourceTime(diff([0; inside]) == 1);
        to = ref.sourceTime(diff([inside; 0]) == -1);
        [len, order] = sort(to - from, 'descend');
        order = order(len >= 2 & (1:numel(len)).' <= 5);
        longest = (robot.firmware.maxRows - 1)*robot.dt - ref.rampTime;
        fprintf('  longest stretches inside every limit but length (a piece can be up to %.1f s):\n', longest);
        for j = order.', fprintf('    %.1f to %.1f s\n', from(j), to(j)); end
        if isempty(order), fprintf('    none of 2 s or more\n'); end
    end
end
