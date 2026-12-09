function imu = readImuCsv(file)
    % one IMU csv in the LLL / CaptureU format (time_s, ax ay az m/s^2, gx gy gz deg/s, ...), read once and cached
    % in tempdir (outside OneDrive and the repo)
    %   imu     t (s), f specific force (N x 3, m/s^2), w rate (N x 3, rad/s), sensor axes
    file = char(file);
    [~, name] = fileparts(file);
    info = dir(file);
    assert(isscalar(info), 'readImuCsv:File', 'no file %s', file);
    cache = fullfile(tempdir, 'hexapodImu', [name '.mat']);
    if isfile(cache) && dir(cache).datenum > info.datenum
        load(cache, 'M');
    else
        M = readmatrix(file, 'NumHeaderLines', 1, 'Range', 'A:G');
        if ~isfolder(fileparts(cache)), mkdir(fileparts(cache)); end
        save(cache, 'M');
    end
    imu = struct('t', M(:,1), 'f', M(:,2:4), 'w', deg2rad(M(:,5:7)));
end
