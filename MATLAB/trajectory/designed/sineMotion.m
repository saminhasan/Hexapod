function motion = sineMotion(cycles)
    % plain sine torso motion at 1.5 Hz, bounce and pitch at twice that
    %   cycles  number of 1.5 Hz cycles
    %   motion  [t x y z Rx Ry Rz] at 1 kHz (s, m, rad)
    f = 1.5;
    t = (0:1e-3:cycles/f)';
    x = zeros(size(t));                         % fore-aft, off
    y = 0.02*sin(2*pi*f*t);                     % sway
    z = 0.04*sin(2*pi*2*f*t);                   % bounce
    Rx = deg2rad(3.0)*sin(2*pi*f*t);            % roll
    Ry = deg2rad(2.5)*sin(2*pi*2*f*t);          % pitch
    Rz = deg2rad(15.0)*sin(2*pi*f*t);           % yaw
    motion = [t, x, y, z, Rx, Ry, Rz];
end
