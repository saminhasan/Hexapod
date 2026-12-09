function [tau, tauMotor, M, bias] = computedTorqueLaw(dyn, x, q, qd, qRef, qdRef, qddRef, wn, zeta)
    % computed torque at one instant, not saturated: tau = M*(qddRef + 2*zeta*wn*(qdRef - qd) + wn^2*(qRef - q)) + bias
    %   dyn                 crankDynamicsModel
    %   x                   6 x 1 platform pose from home (m, rad)
    %   q, qd, qRef, qdRef, qddRef      6 x 1 crank angles, speeds, accelerations (measured and reference)
    %   tau, tauMotor       6 x 1 crank torque, and at the motor (tau/gearRatio) (N m)
    %#codegen
    [M, bias] = crankDynamics(dyn, x, q, qd);
    assert(isscalar(wn) && isscalar(zeta) && wn > 0 && zeta > 0);
    tau = M*(qddRef(:) + 2*zeta*wn*(qdRef(:) - qd(:)) + wn^2*(qRef(:) - q(:))) + bias;
    tauMotor = tau/dyn.gearRatio;
end
