function [t, y] = bumpSequence(amplitudes, sets, dt)
    % one column at a time: 0 -> +A -> hold -> 0, pause, 0 -> -A -> hold -> 0, pause, then the next column;
    % every rise, hold, fall and pause is 1 s, with 1 s of zero before each set
    %   amplitudes  1 x M, one per column
    %   sets        repeats of the whole sequence; dt sample time (s)
    %   t, y        N x 1 times (s), N x M values
    ramp = 1; flat = 1; gap = 1; lead = 1;
    bump = ramp + flat + ramp;
    setTime = lead + numel(amplitudes)*(bump + gap + bump + gap);
    t = (0:dt:sets*setTime)';
    y = zeros(numel(t), numel(amplitudes));
    for rep = 1:sets
        t0 = (rep - 1)*setTime + lead;
        for k = 1:numel(amplitudes)
            for sgn = [1 -1]
                y(:,k) = y(:,k) + sgn*amplitudes(k)*smoothWindow(t, t0, ramp, ramp, t0 + bump);
                t0 = t0 + bump + gap;
            end
        end
    end
end
