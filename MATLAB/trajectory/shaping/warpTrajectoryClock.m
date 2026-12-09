function [warped, info] = warpTrajectoryClock(trajectory, riseTime, fallTime, method)
    % replays a motion on a clock whose rate goes 0 -> 1 -> 0 with smoothWindow edges: it eases in and out with its
    % path untouched, same dt, (riseTime + fallTime)/2 longer
    %   trajectory  [t x y z Rx Ry Rz], evenly sampled
    %   method      interp1 method (default 'spline')
    %   warped      [t x y z Rx Ry Rz]
    %   info        srcTime: source time each output row replays; delay; plateauDelay = riseTime/2 once up to speed
    if nargin < 4 || isempty(method), method = 'spline'; end
    assert(size(trajectory, 2) == 7, 'warpTrajectoryClock:Size', 'trajectory must be N x 7 [t x y z Rx Ry Rz]')
    t = trajectory(:,1);
    x = trajectory(:,2:end);
    dt = t(2) - t(1);
    assert(all(abs(diff(t) - dt) <= 1e-9*dt), 'warpTrajectoryClock:Sampling', 'trajectory must be evenly sampled')

    Tin = t(end) - t(1);
    Tout = Tin + 0.5*(riseTime + fallTime);     % each ramp loses half its length of source time
    tau = (0:round(Tout/dt)).'*dt;
    assert(riseTime + fallTime <= tau(end), 'warpTrajectoryClock:Ramps', ...
        'ramps do not fit, riseTime + fallTime must be <= %.6g s', 2*Tin)
    rate = smoothWindow(tau, 0, riseTime, fallTime, tau(end));
    s = cumtrapz(tau, rate);
    rateScale = Tin/s(end);                     % ~1 + 1e-6, so the last row lands exactly on the end
    s = min(max(s*rateScale, 0), Tin);

    wrapped = all(abs(x(:,4:6)) <= pi + 1e-12, 'all');
    x(:,4:6) = unwrap(x(:,4:6), [], 1);
    xq = interp1(t, x, t(1) + s, method);
    if wrapped, xq(:,4:6) = mod(xq(:,4:6) + pi, 2*pi) - pi; end

    warped = [t(1) + tau, xq];
    info = struct('srcTime', s, 'delay', tau - s, 'plateauDelay', 0.5*riseTime);
end
