function [platform, centerOffset] = placePlatform(robot, src)
    % platform motion for a source motion: the body point moved to the platform origin and centred. A recording's
    % slow drift and mean position aren't known, so for one the translation below 0.5 Hz is dropped and the mean
    % goes where the legs and rod ends have the most room. The motion itself is never changed
    %   src             motionSource output (body, bodyToPlatform, recorded)
    %   platform        [t x y z Rx Ry Rz] of the platform origin from home (s, m, rad)
    %   centerOffset    1 x 3 position taken off the platform motion (m)
    [platform, centerOffset] = rigidTransform(src.body, src.bodyToPlatform);
    if src.recorded
        [b, a] = butter(2, 0.5/(robot.fs/2), 'high');
        platform(:,2:4) = filtfilt(b, a, platform(:,2:4));
        shift = bestShift(robot, platform(:,2:7));
        platform(:,2:4) = platform(:,2:4) + shift;
        centerOffset = -shift;
    end
end

function c = bestShift(robot, x)
    % constant shift (1 x 3, m) that keeps the worst pose of x furthest from the limits. The worst pose jumps between
    % legs and moments, so the plain worst value has corners a direct search stalls on (stairs 34D: 0.98 of the limit
    % where 0.70 was possible). A smooth worst value is minimised instead and sharpened step by step, on every pose
    % (or the 20,000 worst of a long recording, chosen again each round until no other pose takes over)
    opt = optimset('Display', 'off', 'TolX', 1e-6, 'TolFun', 1e-8, 'MaxFunEvals', 2000);
    smoothWorst = @(u, k) max(u) + log(sum(exp(k*(u - max(u)))))/k;
    c = [0 0 0];
    best = inf;
    for it = 1:4
        use = workspaceUse(robot, x + [c 0 0 0]);
        if max(use) < best, best = max(use); cBest = c; end
        [~, order] = sort(use, 'descend');
        near = x(order(1:min(20000, numel(use))),:);
        for k = [20 80 300]
            c = fminsearch(@(c) smoothWorst(workspaceUse(robot, near + [c 0 0 0]), k), c, opt);
        end
        worstAll = max(workspaceUse(robot, x + [c 0 0 0]));
        if worstAll < best, best = worstAll; cBest = c; end
        if worstAll <= max(workspaceUse(robot, near + [c 0 0 0])) + 1e-9, break, end   % no other pose took over
    end
    c = cBest;
end
