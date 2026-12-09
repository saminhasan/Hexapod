function result = inverseDynamicsLagrange(robot, body, t, x, kinematics)
    % crank torques along a platform motion by Lagrange on the upper body's energy: the independent check on
    % inverseDynamics (same model, nothing shared with crankDynamics but the crank side)
    %   inputs as inverseDynamics
    %   result      t, tau (crank, N m), rodForce (N, positive when the rod pushes the platform)
    if nargin < 5, kinematics = []; end
    dyn = crankDynamicsModel(robot, body);
    geom = robot.geom;
    [xd, xdd] = poseRates(t, x, kinematics);
    q = inverseKinematics(geom, x);
    [qd, qdd, u, D] = crankRates(geom, x, xd, xdd);
    n = numel(t);
    [tau, rodForce] = deal(zeros(n, 6));
    step = 1e-5;                                    % M only depends on the angles: differenced at this step
    m = dyn.upperMass; c = dyn.upperCOM; I = dyn.upperInertia; g = dyn.gravity;
    for k = 1:n
        angles = x(k,4:6).';
        [R, E] = xyzRotation(angles);
        rho = (R*geom.platformPoints.').';
        uk = u(:,:,k).';
        A = [uk, cross(rho, uk, 2)];
        Mx = energyMassMatrix(angles, m, c, I);
        Mdot = zeros(6); christoffel = zeros(6, 1);
        gradV = [-m*g; zeros(3, 1)];
        for j = 1:3
            plus = angles; minus = angles;
            plus(j) = plus(j) + step; minus(j) = minus(j) - step;
            [Mp, Rp] = energyMassMatrix(plus, m, c, I);
            [Mm, Rm] = energyMassMatrix(minus, m, c, I);
            dM = (Mp - Mm)/(2*step);
            Mdot = Mdot + dM*xd(k,j+3);
            christoffel(j+3) = xd(k,:)*dM*xd(k,:).';
            gradV(j+3) = -m*g.'*(Rp - Rm)*c/(2*step);
        end
        Q = Mx*xdd(k,:).' + Mdot*xd(k,:).' - christoffel/2 + gradV;   % generalized force on the pose
        f = (A*blkdiag(eye(3), E)).'\Q;                               % rod forces by virtual work
        hq = geom.r*(-sin(q(k,:).').*geom.crankDirections + cos(q(k,:).').*[0 0 1]);
        crank = dyn.jointJ.*qdd(k,:).' - dyn.gravityMassRadius.*(hq*g) + dyn.viscousFriction.*qd(k,:).';
        tau(k,:) = (D(:,k).*f + crank).';
        rodForce(k,:) = f.';
    end
    result = struct('t', t(:), 'tau', tau, 'rodForce', rodForce);
end

function [M, R] = energyMassMatrix(angles, m, c, I)
    % 6 x 6 upper-body mass matrix in pose coordinates, kinetic energy = xd'*M*xd/2
    [R, E] = xyzRotation(angles);
    Jc = [eye(3), -skew3(R*c)*E];
    Jw = [zeros(3), E];
    M = m*(Jc.'*Jc) + Jw.'*(R*I*R.')*Jw;
end
