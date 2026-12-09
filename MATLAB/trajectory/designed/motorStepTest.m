function joints = motorStepTest()
    % motor test, crank angles directly (no inverse kinematics): each motor in turn steps to +1 and -1 rad
    %   joints  [t q1..q6] at 1 kHz (s, rad)
    [t, q] = bumpSequence(ones(1, 6), 1, 1e-3);
    joints = [t, q];
end
