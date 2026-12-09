function torquePD = torquePDSetup(robot, ref, wn, zeta, body)
    % constants for lumpedTorquePD, each motor on its own: tau = tauFF + Kp*(qRef - q) + Kd*(qdRef - qd)
    %   ref         referenceTrajectory
    %   wn, zeta    closed-loop natural frequency (rad/s) and damping per motor
    %   body        mass model the controller assumes (default the lumped one, the plant's own)
    %   torquePD    tauFF (N x 6, inverse dynamics of the reference), Kp, Kd (1 x 6: each motor's inertia at home
    %               times wn^2 and 2*zeta*wn)
    if nargin < 5
        bodies = bodyModels(robot);
        body = bodies(2);
    end
    J = diag(crankDynamics(crankDynamicsModel(robot, body), zeros(6, 1), zeros(6, 1), zeros(6, 1))).';
    torquePD.tauFF = inverseDynamics(robot, body, ref.t, ref.x).tau;
    torquePD.Kp = J*wn^2;
    torquePD.Kd = J*2*zeta*wn;
end
