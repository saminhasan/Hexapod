function makeInputs()
    % input files of the UBC running recordings (how: notes.md). Stops until the two unknowns below are filled in
    sensorPosition = [];        % 3 x 1, where the sensor sat, as a point on the manikin from the platform origin (m)
    forward = [];               % sensor axis that points forward: [1 0 0] or [-1 0 0]
    assert(~isempty(sensorPosition) && ~isempty(forward), 'makeInputs:Ubc', ...
        'fill in where the UBC sensor sat and which way its x axis pointed, see notes.md');
    here = fileparts(mfilename('fullpath'));
    run(fullfile(here, '..', '..', 'startup.m'));
    for f = dir(fullfile(here, 'IMUData', '*.mat')).'
        d = load(fullfile(f.folder, f.name), 'data_mtl').data_mtl;      % t (s), a (m/s^2), w (deg/s), id
        imu = struct('t', d(:,1) - d(1,1), 'f', d(:,2:4), 'w', deg2rad(d(:,5:7)));
        pose = imuToPose(imu, [], [], forward);                         % no standing: zero angles = average posture
        name = "ubc_" + erase(f.name, ".mat");
        saveInput(name, sensorToPlatform(pose(:,1), pose(:,2:4), eul2rotm(pose(:,5:7), 'XYZ'), sensorPosition), ...
            "ubcv/IMUData/" + f.name + ", imuToPose");
    end
end
