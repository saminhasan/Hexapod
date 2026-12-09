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
        shift = bestShift(robot, platform(:,2:7), [0 0 0]);
        platform(:,2:4) = platform(:,2:4) + shift;
        centerOffset = -shift;
    end
end

function c = bestShift(robot, x, c)
    % constant shift c (1 x 3, m) that keeps the worst pose of x furthest from the limits: optimised on the poses
    % near the worst, then every pose rechecked, until no other pose takes over
    opt = optimset('Display', 'off', 'TolX', 1e-5, 'TolFun', 1e-5, 'MaxFunEvals', 600);
    for it = 1:6
        use = workspaceUse(robot, x + [c, 0 0 0]);
        xs = x(use > max(use) - 0.3,:);
        f = @(c) max(workspaceUse(robot, xs + [c, 0 0 0]));
        cNew = fminsearch(f, fminsearch(f, c, opt), opt);   % restarted: the worst pose switches, the max isn't smooth
        if max(workspaceUse(robot, x + [cNew, 0 0 0])) >= max(use) - 1e-4, break, end
        c = cNew;
    end
end
