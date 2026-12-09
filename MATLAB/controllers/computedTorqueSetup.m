function computedTorque = computedTorqueSetup(robot, ref, wn, zeta, body)
    % constants for lumpedComputedTorque, full computed torque with the pose from forward kinematics:
    %   tau = M(q, x)*(qddRef + 2*zeta*wn*(qdRef - qd) + wn^2*(qRef - q)) + bias(q, qd, x)
    %   ref             referenceTrajectory
    %   wn, zeta        closed-loop natural frequency (rad/s) and damping
    %   body            mass model the controller assumes (default the lumped one, the plant's own)
    %   computedTorque  dyn (crankDynamicsModel), xRef (commanded pose per row, where forward kinematics starts:
    %                   always within mm of the real pose, so the block needs no memory), dt, wn, zeta
    if nargin < 5
        bodies = bodyModels(robot);
        body = bodies(2);
    end
    computedTorque.dyn = crankDynamicsModel(robot, body);
    computedTorque.xRef = ref.x;
    computedTorque.dt = ref.t(2) - ref.t(1);
    computedTorque.wn = wn;
    computedTorque.zeta = zeta;
end
