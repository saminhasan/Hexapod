function [d, dAxis, yd] = estimateDelay(t, y, tr, yr, dMax)
    % one lag for all axes so the reference yr(t - d) best matches the measured y(t); axes are weighted by their
    % reference variance so m and rad add up, axes that don't move are skipped
    %   t, y    N x 1 times (s), N x M measured
    %   tr, yr  reference times and values
    %   dMax    search range +-dMax (s)
    %   d       lag (s); dAxis 1 x M the same fit per axis (should all be close to d); yd reference shifted onto t
    pp = spline(tr, yr.');
    f = @(d) ppval(pp, min(max(t.' - d, tr(1)), tr(end))).';
    J = @(d, w) sum(mean((y - f(d)).^2).*w);
    opt = optimset('TolX', 1e-7);
    w = 1./var(yr);
    w(var(yr) < 1e-12) = 0;
    d = fminbnd(@(d) J(d, w), -dMax, dMax, opt);
    dAxis = arrayfun(@(i) fminbnd(@(d) J(d, (1:size(y, 2)) == i), -dMax, dMax, opt), 1:size(y, 2));
    dAxis(w == 0) = NaN;
    if abs(d) > 0.99*dMax, warning('estimateDelay:Range', 'delay hit dMax = %.4f s, increase dMax', dMax); end
    yd = f(d);
end
