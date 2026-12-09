function motion = stepMotion(sets)
    % smooth +/- steps on one axis at a time: x, y 1 cm, z 4 cm, Rx, Ry 10 deg, Rz 15 deg
    %   sets    repeats of the whole sequence
    %   motion  [t x y z Rx Ry Rz] at 1 kHz (s, m, rad)
    [t, x] = bumpSequence([0.01, 0.01, 0.04, deg2rad(10.0), deg2rad(10.0), deg2rad(15.0)], sets, 1e-3);
    motion = [t, x];
end
