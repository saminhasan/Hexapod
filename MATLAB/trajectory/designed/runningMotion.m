function motion = runningMotion(steps)
    % synthetic running torso motion, 3 steps/s: runningBounce plus fore-aft, sway, roll, 10 deg lean, yaw
    %   steps   number of steps (one step = 1/3 s, a stride is two)
    %   motion  [t x y z Rx Ry Rz] at 1 kHz (s, m, rad)
    p = 1/3;                % step period, 0.33 to 0.44 s; p = 0.40 gives z -6..+2 cm
    t = (0:1e-3:p*steps)';
    tShift = 0.192*p;       % lines up with the camera capture, 0.064 s at p = 1/3
    [z, tE] = runningBounce(t, p, tShift);
    ws = 2*pi/p;            % step
    wst = pi/p;             % stride
    tC = tE - tShift;       % peak vertical load
    tOn = tC - 0.10;        % contact onset, ~200 ms of stance
    x = 0.010 - 0.012*cos(ws*(t - tC));                         % fore-aft, in phase with the bounce
    y = 0.010*cos(wst*(t - tC));                                % sway toward the stance side
    Rx = deg2rad(3.0)*cos(wst*(t - tC));                        % roll
    Ry = deg2rad(10) + deg2rad(2.0)*cos(ws*(t - tC + 0.03));    % 10 deg forward lean + ripple
    Rz = deg2rad(8.0)*cos(wst*(t - tOn));                       % yaw, turned left when the right foot is forward
    motion = [t, x, y, z, Rx, Ry, Rz];
end
