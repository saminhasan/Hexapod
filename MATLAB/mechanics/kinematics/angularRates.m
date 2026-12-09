function [w, alpha] = angularRates(x, xd, xdd)
    % world-frame angular velocity and acceleration from the XYZ Euler angles and their rates:
    % w = E*etad, alpha = E*etadd + Edot*etad (see deriveInverseDynamics)
    %   x, xd, xdd  N x 6 pose, rate, acceleration (only the angle columns are used)
    %   w, alpha    N x 3 (rad/s, rad/s^2)
    n = size(x, 1);
    [~, E, Ea, Eb] = xyzRotation(x(:,4:6));
    rates = reshape(xd(:,4:6).', 3, 1, n);
    w = reshape(pagemtimes(E, rates), 3, n).';
    alpha = reshape(pagemtimes(E, reshape(xdd(:,4:6).', 3, 1, n)) ...
        + pagemtimes(Ea.*rates(1,1,:) + Eb.*rates(2,1,:), rates), 3, n).';
end
