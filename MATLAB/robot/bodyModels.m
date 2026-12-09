function bodies = bodyModels(robot)
    % mass models of the two bodies the sims use: [cad, lumped] (kg, m, kg m^2 about each body's own COM, COMs in
    % the platform frame). cad is summed from cad/Hexapod_DataFile.m and frozen here (edit it if a solid changes);
    % arms are reduced to their radial COM; reflectedInertia is the rotor seen at the crank
    %   bodies  1 x 2 struct: name, platform*, torso*, rodMass, arm*, reflectedInertia, gravity, viscousFriction,
    %           gearRatio
    run(fullfile(fileparts(mfilename('fullpath')), 'cad', 'Hexapod_DataFile.m'));
    m = [smiData.Solid.mass];

    cad.name = 'cad';
    cad.platformMass = m(22) + 6*m(12) + 3*m(25) + 6*m(24) + 6*m(23) + 12*m(26) + 12*m(17);
    cad.platformCOM = [0; 0; 0.0201231801];
    cad.platformInertia = diag([0.0116545883, 0.0116545883, 0.0218994532]);
    cad.torsoMass = 2.5;                % the torso.STL blocks carry a literal 2.5 kg
    cad.torsoCOM = [0; 0; 0.2205];
    cad.torsoInertia = [0.0378430359, -0.0000742720, 0.00221245392;     % volume integral of torso.STL
        -0.0000742720, 0.0287118993, 0.000104256524;
        0.00221245392, 0.000104256524, 0.0234715779];
    cad.rodMass = sum(m(19:21));
    cad.armMass = m(18) + m(12) + m(13) + m(15) + 3*m(10) + m(17) + m(14);
    cad.armCOM = 0.0570759746;
    cad.armInertia = 0.00104953726;
    cad.reflectedInertia = robot.motor.reflectedInertia + smiData.Solid(16).MoI(3)*1e-6; % inertia block + CAD rotor
    cad.gravity = [0; 0; -robot.g];
    cad.viscousFriction = 0;
    cad.gearRatio = robot.motor.N;

    lumped = cad;
    lumped.name = 'lumped';
    lumped.platformMass = robot.mass.platform;
    lumped.platformCOM = zeros(3, 1);
    lumped.platformInertia = polygonInertia(robot.geom.platformPoints(:,1:2), robot.mass.platform, 0.02);
    lumped.torsoCOM = [0; 0; 0.192];
    lumped.rodMass = robot.mass.rod;
    lumped.armMass = robot.mass.arm;
    lumped.armCOM = robot.geom.r/2;
    lumped.armInertia = robot.mass.arm*(robot.geom.r^2 + (robot.geom.r/10)^2)/12;
    lumped.reflectedInertia = robot.motor.reflectedInertia;
    bodies = [cad, lumped];
end

function I = polygonInertia(vertices, mass, thickness)
    % inertia about the COM of a uniform plate: the centred polygon (N x 2) extruded by thickness
    x = vertices(:,1); y = vertices(:,2);
    xn = circshift(x, -1); yn = circshift(y, -1);
    c = x.*yn - xn.*y;
    area = sum(c)/2;
    assert(abs(area) >= eps, 'bodyModels:Polygon', 'platform polygon has zero area')
    xx = mass*sum((y.^2 + y.*yn + yn.^2).*c)/(12*area);
    yy = mass*sum((x.^2 + x.*xn + xn.^2).*c)/(12*area);
    xy = -mass*sum((2*x.*y + x.*yn + xn.*y + 2*xn.*yn).*c)/(24*area);
    I = [xx + mass*thickness^2/12, xy, 0; xy, yy + mass*thickness^2/12, 0; 0, 0, xx + yy];
end
