function w = smoothWindow(t, a, riseTime, fallTime, b)
    % 0 before a, rises to 1 over riseTime, falls back to 0 by b over fallTime; the edges are exp(-1/s) blends,
    % so every derivative is zero at the corners
    %   t   times (s), any shape      w   same shape as t
    assert(riseTime >= 0 && fallTime >= 0 && b > a && a + riseTime <= b - fallTime, ...
        'smoothWindow:Ramps', 'rise and fall do not fit in [a, b]')
    w = zeros(size(t));
    w(t >= a + riseTime & t <= b - fallTime) = 1;
    if riseTime == 0
        w(t >= a & t <= b - fallTime) = 1;
    else
        k = t > a & t < a + riseTime;
        s = (t(k) - a)./riseTime;
        w(k) = exp(-1./s)./(exp(-1./s) + exp(-1./(1 - s)));
    end
    if fallTime == 0
        w(t >= a + riseTime & t < b) = 1;
    else
        k = t > b - fallTime & t < b;
        s = (t(k) - (b - fallTime))./fallTime;
        w(k) = exp(-1./(1 - s))./(exp(-1./s) + exp(-1./(1 - s)));
    end
    w(t <= a | t >= b) = 0;
end
