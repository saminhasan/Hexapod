function robot = hexapodRobot()
    % the hexapod as one numeric struct (m, kg, kg m^2, rad, s): geometry, lumped masses, motor, drive, joint limits,
    % torso IMU. Every model and script reads it, so it stays numeric (no handles, no strings)
    robot.g = 9.80665;
    robot.fs = 1000;                    % qRef row rate = firmware tick (Hz)
    robot.dt = 1/robot.fs;
    robot.torsoOffset = [0; 0; 0.1];    % platform origin from the point the designed motions describe, body axes

    % torso manikin, read by every model: height of its COM above the platform origin (its mass is below), and its
    % IMU (from the CAD): position from the platform origin, and its axes (x up, y side, z out of the chest, tilted
    % 26.6 deg back) as columns in platform axes
    robot.torsoHeight.cad = 0.2205;
    robot.torsoHeight.lumped = 0.192;
    robot.imu.position = [0.08076; -0.0010; 0.3205];
    robot.imu.axes = quat2rotm([0.0020 0.5258 0.0001 0.8506]);

    % rotary Stewart layout: crank radius r, rod n*r, base joints (rB, dB), platform joints (rP, dP)
    r = 0.1; n = 3.5878; rB = 0.1160; dB = 0.106/2; rP = 0.086602254038; dP = 0.02;
    gamma = deg2rad(repelem([0, 120, 240], 2)) + deg2rad(180);
    beta = gamma + repmat([-pi/2, pi/2], 1, 3);
    geom.r = r;
    geom.n = n;
    geom.rodLength = n*r;
    geom.rB = rB; geom.dB = dB; geom.rP = rP; geom.dP = dP;
    geom.gammaB = gamma; geom.betaB = beta;
    geom.gammaP = gamma; geom.betaP = beta;
    geom.base = [rB*cos(gamma) + dB*cos(beta); rB*sin(gamma) + dB*sin(beta); zeros(1, 6)]';     % crank pivots
    geom.crankTip = geom.base + [r*cos(beta); r*sin(beta); zeros(1, 6)]';                       % at zero angle
    geom.platformPoints = [rP*cos(gamma) + dP*cos(beta); rP*sin(gamma) + dP*sin(beta); zeros(1, 6)]'; % platform frame
    P = geom.platformPoints;
    P(:,3) = sqrt(geom.rodLength^2 - sum((geom.crankTip - P).^2, 2));
    geom.platformJoints = P;            % at home, base frame
    geom.home = [0; 0; mean(P(:,3))'];  % platform origin at home; poses are relative to it
    geom.crankDirections = [cos(beta(:)), sin(beta(:)), zeros(6, 1)];
    geom.rodQuat = zeros(6, 4);         % rod orientation at home, initial state of the Simscape joints
    for i = 1:6
        u = rotz(rad2deg(beta(i))) * rotx(90);
        geom.rodQuat(i,:) = quatBetween([1; 0; 0], u\(P(i,:) - geom.crankTip(i,:))');
    end
    robot.geom = geom;

    % masses: the torso for every model, the rest for the lumped ones (the CAD models carry their own, see bodyModels)
    robot.mass.torso = 2.5;
    robot.mass.platform = 2.0;
    robot.mass.rod = 0.55;
    robot.mass.arm = 0.33;

    % motor + 9:1 gearbox; limits at the crank
    N = 9;
    Jm = 12.1013101225e-5;
    robot.motor.N = N;
    robot.motor.rotorInertia = Jm;              % motor side
    robot.motor.reflectedInertia = Jm*N^2;      % crank side
    robot.motor.peakTorque = 45;                % N m at the crank (the actuator's output), datasheet
    robot.motor.ratedTorque = 13;               % N m at the crank, datasheet
    robot.motor.maxSpeed = 12;                  % rad/s at the crank, where the firmware cuts the speed command
    robot.motor.Kt = 0.28;                      % N m/A at the rotor, datasheet, on the safe side
    cr = 1e-2; cl = 1e-2;                       % the lumped model shows the reflected rotor as this solid cylinder
    robot.motor.cylinder = struct('radius', cr, 'length', cl, 'density', (2*(Jm*N^2))/(pi*cr^4*cl));

    % SteadyWin driver in velocity mode, identified: speed/command = a/(s + b)
    robot.drive.a = 41.81;
    robot.drive.b = 31.72;

    % slave firmware (SuC.ino): 372 KiB of 16-byte rows; it loops the file, so a longer one would be cut
    % and jump back to row 0 mid-motion
    robot.firmware.maxRows = floor(372*1024/16);

    robot.joint.sphericalLimitDeg = 27.5;       % rod-end cone limit
    robot.joint.reachLimit = 0.98;              % leg reach limit, see inverseKinematics (1 = crank and rod in line)
    % ball screws the rod ends turn on (CAD): along the crank axis at the crank, radial at the platform
    robot.joint.crankScrews = cross(geom.crankDirections, repmat([0 0 1], 6, 1), 2);
    robot.joint.platformScrews = [cos(gamma(:)), sin(gamma(:)), zeros(6, 1)];
end

function q = quatBetween(u, v)
    % unit quaternion [w x y z] of the shortest rotation taking direction u onto v
    a = acos(dot(u, v)/(norm(u)*norm(v)));
    k = cross(u, v)/norm(cross(u, v));
    q = [cos(a/2), k(:).'*sin(a/2)];
    q = q/norm(q);
end
