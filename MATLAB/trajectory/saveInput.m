function saveInput(name, motion, madeFrom, imuPosition, imu)
    % the one format of input/: every recordings/<dataset>/makeInputs.m saves its motions through here
    %   name            says what is in the file: <dataset>_<person>_<activity>_<step rate>
    %   motion          [t x y z Rx Ry Rz] of the platform origin from home (s, m, rad, XYZ Euler), one row per ms,
    %                   x forward (the manikin's chest), y left, z up; t on the recording's own clock
    %   madeFrom        one line: the recording and the script it came through
    %   imuPosition     robot.imu.position when the motion was put at the manikin's IMU (motionSource refuses the file
    %                   once that has moved), else left out
    %   imu             what the person's sensor read there on the same rows, for the comparison after a simulation:
    %                   [ax ay az wx wy wz] (m/s^2 with gravity, rad/s), axes as above when standing upright; or left out
    if nargin < 4, imuPosition = []; end
    if nargin < 5, imu = []; end
    assert(isempty(imu) || isequal(size(imu), [size(motion, 1), 6]), 'saveInput:Imu', '%s: imu must be N x 6', name);
    imu = single(imu);
    assert(size(motion, 2) == 7 && all(isfinite(motion), 'all'), 'saveInput:Motion', '%s: motion must be N x 7, finite', name);
    assert(all(abs(diff(motion(:,1)) - 1e-3) < 1e-9), 'saveInput:Rate', '%s: motion must have one row per ms', name);
    motion(:,2:4) = motion(:,2:4) - mean(motion(:,2:4));        % the mean position isn't known, placePlatform picks it
    file = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'input', name + ".mat");
    save(file, 'motion', 'madeFrom', 'imuPosition', 'imu');
    fprintf('%s.mat  %.1f s\n', name, motion(end,1) - motion(1,1));
end
