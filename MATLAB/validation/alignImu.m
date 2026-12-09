function L = alignImu(predicted, measured, cutoffHz)
    % puts the measured IMU on the predicted one's clock: both low passed, the capture offset found, 1 kHz
    %   predicted, measured     t (s), f (N x 3, m/s^2), w (N x 3, rad/s), same axes; measured on its own clock
    %   cutoffHz                low pass on both (Hz)
    %   L.t, L.predicted, L.measured    N x 1, N x 6 [f (m/s^2) w (deg/s)]
    %   L.offset    t_predicted = t_measured + offset (s); L.r, L.rmse per channel
    fs = 1000;
    [b, a] = butter(4, cutoffHz/(fs/2));
    ts = (ceil(predicted.t(1)*fs):floor(predicted.t(end)*fs))'/fs;
    P = filtfilt(b, a, interp1(predicted.t, [predicted.f, rad2deg(predicted.w)], ts));
    fsMeasured = 1/median(diff(measured.t));
    [b, a] = butter(4, cutoffHz/(fsMeasured/2));      % at its own rate before going to 1 kHz
    tm = (measured.t(1):1/fs:measured.t(end))';
    M = interp1(measured.t, filtfilt(b, a, [measured.f, rad2deg(measured.w)]), tm);

    % coarse lag off the motion envelope (start, stop, ramps), then fine lag within +-0.3 s: a periodic motion
    % repeats every step, so the fine search alone could land a step off
    envelope = @(x) movmean(abs(x - mean(x)), fs);
    lag = bestLag(envelope(P), envelope(M), []);
    lag = bestLag(P, M, lag + (-300:300));
    L.offset = ts(1) - tm(1) + lag/fs;
    k = ts >= tm(1) + L.offset & ts <= tm(end) + L.offset;
    L.t = ts(k);
    L.predicted = P(k,:);
    L.measured = interp1(tm + L.offset, M, L.t);
    L.r = diag(corr(L.predicted, L.measured)).';
    L.rmse = rms(L.predicted - L.measured);
end

function lag = bestLag(x, y, window)
    % lag (samples) where the summed per-channel cross-correlation peaks, x(n + lag) ~ y(n)
    n = max(size(x, 1), size(y, 1));
    c = 0;
    for k = 1:size(x, 2), c = c + xcorr(normalize(x(:,k)), normalize(y(:,k)), n); end
    lags = (-n:n)';
    if ~isempty(window), c(~ismember(lags, window)) = -inf; end
    [~, i] = max(c);
    lag = lags(i);
end
