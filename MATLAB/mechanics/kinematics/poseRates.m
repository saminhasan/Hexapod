function [xd, xdd] = poseRates(t, x, kinematics)
    % pose rate and acceleration in Euler form, by differentiating the pose or from measured world-frame rates
    %   t, x        N x 1 times (s, increasing, at least 5), N x 6 poses from home (m, rad)
    %   kinematics  optional world-frame N x 3 each: linearVelocity, linearAcceleration, angularVelocity,
    %               angularAcceleration (e.g. Simscape logs)
    %   xd, xdd     N x 6 (m/s, rad/s Euler rates; m/s^2, rad/s^2)
    t = t(:);
    validateattributes(x, {'numeric'}, {'real', 'finite', '2d', 'ncols', 6}, 'poseRates', 'x');
    if numel(t) < 5 || numel(t) ~= size(x, 1) || any(diff(t) <= 0)
        error('poseRates:Time', 'need at least five rows with strictly increasing times');
    end
    if any(abs(cos(x(:,5))) < 1e-7), error('poseRates:EulerSingular', 'XYZ Euler singularity (pitch at 90 deg)'); end
    if nargin < 3 || isempty(kinematics)
        x(:,4:6) = unwrap(x(:,4:6), [], 1);
        [xd, xdd] = timeDerivative(t, x);
        return
    end
    names = {'linearVelocity', 'linearAcceleration', 'angularVelocity', 'angularAcceleration'};
    valid = @(v) isnumeric(v) && isreal(v) && isequal(size(v), [numel(t) 3]) && all(isfinite(v), 'all');
    if ~isstruct(kinematics) || ~all(isfield(kinematics, names)) || ~all(cellfun(@(f) valid(kinematics.(f)), names))
        error('poseRates:Kinematics', 'kinematics needs finite real N x 3 %s, %s, %s and %s', names{:});
    end
    [xd, xdd] = deal(zeros(size(x)));
    xd(:,1:3) = kinematics.linearVelocity;
    xdd(:,1:3) = kinematics.linearAcceleration;
    [~, E, Ea, Eb] = xyzRotation(x(:,4:6));
    for k = 1:numel(t)     % omega = E*rates, alpha = E*accelerations + Edot*rates
        rates = E(:,:,k)\kinematics.angularVelocity(k,:).';
        xd(k,4:6) = rates.';
        xdd(k,4:6) = (E(:,:,k)\(kinematics.angularAcceleration(k,:).' - (Ea(:,:,k)*rates(1) + Eb(:,:,k)*rates(2))*rates)).';
    end
end
