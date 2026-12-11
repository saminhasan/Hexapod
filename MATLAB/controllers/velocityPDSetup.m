function velocityPD = velocityPDSetup()
    % gains of the per-motor velocity loop in cadVelocityPD, the same law the firmware runs:
    %   command = Kv*qdRef + Kp*(qRef - q) - Kd*wf*s/(s + wf)*q,   drive speed = a/(s + b)*command (robot.drive)
    % These are the simulation's. The hexapod oscillated, so it is run softer and more damped (lower Kv, higher Kd, set
    % from its PC app) and lags a few ms more. The pole placement they started from, kept for reference:
    %   bw = 21 Hz, zeta = 1, wn = 2*pi*bw/sqrt(1 - 2*zeta^2 + sqrt(2 - 4*zeta^2 + 4*zeta^4)),
    %   p3 = b + wf - 2*zeta*wn, Kp = p3*wn^2/(a*wf), Kd = (wn^2 + 2*zeta*wn*p3 - b*wf - a*Kp)/(a*wf), Kv = Kd + b/a
    velocityPD.Kp = 101;
    velocityPD.Kd = 1.1;
    velocityPD.Kv = 0.75;
    velocityPD.wf = 2*pi*100;   % derivative filter (rad/s)
end
