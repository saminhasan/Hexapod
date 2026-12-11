function motion = sensorToPlatform(t, position, R, sensorPosition)
    % the platform motion that moves a point on the manikin the way a body-worn sensor moved
    %   t               N x 1 (s), 1 kHz
    %   position        N x 3 sensor position (m), x forward, y left, z up
    %   R               3 x 3 x N body -> level frame, identity = standing upright
    %   sensorPosition  3 x 1 that point on the manikin, from the platform origin (m)
    %   motion          [t x y z Rx Ry Rz] of the platform origin (s, m, rad, XYZ Euler). Slow lean at the sensor
    %                   becomes slow travel here, which an IMU can't know, so translation below 0.5 Hz is dropped
    motion = rigidTransform([t, position, rotm2eul(R, 'XYZ')], -sensorPosition);
    [b, a] = butter(2, 0.5/(1000/2), 'high');
    motion(:,2:4) = filtfilt(b, a, motion(:,2:4));
end
