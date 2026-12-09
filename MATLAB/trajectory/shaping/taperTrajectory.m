function tapered = taperTrajectory(trajectory, riseTime, fallTime)
    % scales every pose column by a smoothWindow, so the motion starts and ends at home
    %   trajectory  [t x ...] (s, then any columns)
    %   riseTime, fallTime (s), must fit inside the trajectory
    t = trajectory(:,1);
    assert(riseTime + fallTime <= t(end) - t(1), 'taperTrajectory:Ramps', ...
        'ramps do not fit, riseTime + fallTime must be <= %.6g s', t(end) - t(1))
    tapered = [t, trajectory(:,2:end).*smoothWindow(t, t(1), riseTime, fallTime, t(end))];
end
