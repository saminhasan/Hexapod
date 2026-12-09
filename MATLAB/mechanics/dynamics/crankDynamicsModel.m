function dyn = crankDynamicsModel(robot, body)
    % the numbers crankDynamics needs for one body model; build once (it is also a MATLAB Function block parameter)
    %   body    one of bodyModels, or any struct with the same mass fields
    %   dyn     geom, per-crank inertia and gravity lever, gravity, friction, gear ratio, and the upper body
    %           (platform + torso + upper rod halves as one rigid body: mass, COM and inertia, platform frame)
    p = fillBody(body);
    dyn.geom = robot.geom;
    dyn.jointJ = p.reflectedInertia + p.armInertia + p.armMass.*p.armCOM.^2 + p.rodMass*robot.geom.r^2/2;
    dyn.gravityMassRadius = p.armMass.*p.armCOM/robot.geom.r + p.rodMass/2;
    dyn.gravity = p.gravity;
    dyn.viscousFriction = p.viscousFriction;
    dyn.gearRatio = p.gearRatio;
    [dyn.upperMass, dyn.upperCOM, dyn.upperInertia] = upperBody(robot.geom, p);
end

function [m, c, I] = upperBody(geom, p)
    % platform + torso + upper rod halves: mass, COM and inertia about that COM (platform frame)
    masses = [p.platformMass; p.torsoMass; p.rodMass/2];
    centres = [p.platformCOM, p.torsoCOM, geom.platformPoints.'];
    m = sum(masses);
    c = zeros(3, 1);
    if m > 0, c = centres*masses/m; end
    I = p.platformInertia + p.torsoInertia;
    for i = 1:8
        d = centres(:,i) - c;
        I = I + masses(i)*(dot(d, d)*eye(3) - d*d.');
    end
end

function p = fillBody(p)
    % checks a body model and fills it out: COMs and gravity as columns, limb values 6 x 1, friction 0, gear 9
    names = {'platformMass', 'platformCOM', 'platformInertia', 'torsoMass', 'torsoCOM', 'torsoInertia', ...
        'rodMass', 'armMass', 'armCOM', 'armInertia', 'reflectedInertia', 'gravity'};
    if ~isstruct(p) || ~isscalar(p) || ~all(isfield(p, names))
        error('crankDynamicsModel:Body', 'body must be a scalar struct with %s', strjoin(names, ', '));
    end
    if ~isfield(p, 'viscousFriction'), p.viscousFriction = 0; end
    if ~isfield(p, 'gearRatio'), p.gearRatio = 9; end
    validateattributes(p.platformMass, {'numeric'}, {'real', 'finite', 'scalar', 'nonnegative'});
    validateattributes(p.torsoMass, {'numeric'}, {'real', 'finite', 'scalar', 'nonnegative'});
    validateattributes(p.gearRatio, {'numeric'}, {'real', 'finite', 'scalar', 'positive'});
    for f = {'platformCOM', 'torsoCOM', 'gravity'}
        validateattributes(p.(f{1}), {'numeric'}, {'real', 'finite', 'vector', 'numel', 3});
        p.(f{1}) = p.(f{1})(:);
    end
    for f = {'platformInertia', 'torsoInertia'}
        I = p.(f{1});
        validateattributes(I, {'numeric'}, {'real', 'finite', 'size', [3 3]});
        if norm(I - I.', 'fro') > 1e-10*max(1, norm(I, 'fro')) || min(eig((I + I.')/2)) < -1e-12
            error('crankDynamicsModel:Inertia', 'body.%s must be symmetric positive semidefinite', f{1});
        end
    end
    for f = {'rodMass', 'armMass', 'armCOM', 'armInertia', 'reflectedInertia', 'viscousFriction'}
        v = p.(f{1});
        validateattributes(v, {'numeric'}, {'real', 'finite', 'vector', 'nonnegative'});
        if isscalar(v), p.(f{1}) = repmat(v, 6, 1);
        elseif numel(v) == 6, p.(f{1}) = v(:);
        else, error('crankDynamicsModel:Body', 'body.%s must be scalar or six elements', f{1});
        end
    end
end
