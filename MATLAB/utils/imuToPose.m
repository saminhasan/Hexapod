function pose = imuToPose(imu, level, bias, forward)
    % pose of the point an IMU sits on, at 1 kHz, in a level frame (x forward, y left, z up). The gyro carries the
    % orientation, gravity stops the tilt drifting; translation and heading below 0.5 Hz are drift and dropped,
    % tilt is kept; 0..100 Hz kept
    %   imu      t (s), f specific force (N x 3, m/s^2), w rate (N x 3, rad/s), sensor axes
    %   level    the upright posture, zero angles: [t1 t2] standing window of this recording, or the specific force
    %            read standing (1 x 3, e.g. from a calibration trial); default the recording's average posture
    %   bias     gyro bias: [t1 t2] window that is truly still, or 1 x 3 (rad/s); default none
    %   forward  sensor axis that points forward, flattened onto the level plane (default [0 0 1], out of the chest)
    %   pose     [t x y z Rx Ry Rz] (s, m, rad), t on the recording's clock
    if nargin < 2, level = []; end
    if nargin < 3, bias = []; end
    if nargin < 4, forward = [0 0 1]; end
    fs = 1000;
    g = 9.80665;
    driftHz = 0.5;

    % level frame: up from gravity, forward from the chosen sensor axis flattened
    if numel(level) == 3, up = level(:);
    elseif isempty(level), up = mean(imu.f).';
    else, up = mean(imu.f(imu.t > level(1) & imu.t < level(2),:)).';
    end
    up = up/norm(up);
    fw = forward(:)/norm(forward) - (up.'*forward(:)/norm(forward))*up;
    fw = fw/norm(fw);
    R0 = [fw.'; cross(up, fw).'; up.'];
    x = [imu.f*R0.', imu.w*R0.'];
    fsIn = 1/median(diff(imu.t));
    [b, a] = butter(4, min(100/(fsIn/2), 0.99));
    [P, Q] = rat(fs/fsIn);
    x = resample(filtfilt(b, a, x), P, Q);
    t = (0:size(x, 1)-1).'/fs;
    f = x(:,1:3);
    w = x(:,4:6);
    if numel(bias) == 3, w = w - bias(:).'*R0.';
    elseif ~isempty(bias), w = w - mean(w(t > bias(1) - imu.t(1) & t < bias(2) - imu.t(1),:));
    end

    % orientation: gyro step by step; gravity, averaged in the level frame (where the bounce averages out, not in the
    % body frame where pitching in step with the bounce would read as lean), only stops the tilt drifting
    R = integrateGyro(w, fs);
    [b, a] = butter(2, 0.3/(fs/2));
    for it = 1:4
        G = filtfilt(b, a, squeeze(pagemtimes(R, permute(f, [2 3 1]))).');
        G = G./vecnorm(G, 2, 2);
        ax = cross(G, repmat([0 0 1], size(G, 1), 1), 2);
        ang = asin(min(vecnorm(ax, 2, 2), 1));
        R = pagemtimes(axang2rotm([ax./max(vecnorm(ax, 2, 2), eps), ang]), R);
    end
    [b, a] = butter(2, driftHz/(fs/2));
    psi = filtfilt(b, a, unwrap(squeeze(atan2(R(2,1,:), R(1,1,:)))));
    R = pagemtimes(axang2rotm([zeros(numel(psi), 2), ones(numel(psi), 1), -psi]), R);   % slow heading out

    % position: specific force to the level frame, gravity out, integrated twice
    p = fftIntegrate(squeeze(pagemtimes(R, permute(f, [2 3 1]))).' - [0 0 g], fs, driftHz, 2);
    pose = [t + imu.t(1), p, rotm2eul(R, 'XYZ')];
end

function R = integrateGyro(w, fs)
    % body rates (N x 3, rad/s) -> rotations body -> world (3 x 3 x N) from identity, quaternion stepped at mid rate
    n = size(w, 1);
    Q = zeros(n, 4);
    q = [1 0 0 0];
    Q(1,:) = q;
    for k = 2:n
        v = (w(k-1,:) + w(k,:))/(2*fs);
        th = norm(v);
        dq = [1 0 0 0];
        if th > 0, dq = [cos(th/2), sin(th/2)*v/th]; end
        q = [q(1)*dq(1) - q(2:4)*dq(2:4).', q(1)*dq(2:4) + dq(1)*q(2:4) + cross(q(2:4), dq(2:4))];
        q = q/norm(q);
        Q(k,:) = q;
    end
    R = quat2rotm(Q);
end

function y = fftIntegrate(x, fs, fc, order)
    % order-th time integral of the columns of x in the frequency domain: below fc/2 removed, fc/2..fc tapered in;
    % 30 s of zero padding so the end of a recording doesn't wrap onto its start
    pad = 30*fs;
    n0 = size(x, 1);
    x = [zeros(pad, size(x, 2)); x - mean(x); zeros(pad, size(x, 2))];
    N = size(x, 1);
    f = (0:N-1).'*fs/N;
    f(f > fs/2) = f(f > fs/2) - fs;
    af = abs(f);
    H = zeros(N, 1);
    k = af >= fc/2;
    H(k) = 1./(2i*pi*f(k)).^order;
    taper = af >= fc/2 & af < fc;
    H(taper) = H(taper).*(1 - cos(pi*(af(taper) - fc/2)/(fc/2)))/2;
    y = real(ifft(fft(x).*H));
    y = y(pad+1:pad+n0,:);
    y = y - mean(y);
end
