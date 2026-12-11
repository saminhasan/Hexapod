function makeInputs()
    % input files of the camera capture: one running cycle (z and rotations, x and y stay 0) repeated 15 times, as
    % captured and with its bounce swapped for the designed one (how: notes.md)
    here = fileparts(mfilename('fullpath'));
    run(fullfile(here, '..', '..', 'startup.m'));
    robot = hexapodRobot();
    cycles = 15;
    data = table2array(readtable(fullfile(here, 'Rots100.csv')));       % t (s), x y z (m), Rx Ry Rz (deg)
    ts = mean(diff(data(:,1)));
    tEnd = (data(end,1) + ts)*cycles - ts;
    cycle = data(:,4:7) - mean(data(:,4:7));
    cycle(:,2:4) = deg2rad(cycle(:,2:4));
    t = (0:1e-3:tEnd)';
    motion = [t, zeros(numel(t), 2), spline((0:ts:tEnd)', repmat(cycle, cycles, 1)', t')'];
    saveInput("camera_run_15cycles", rigidTransform(motion, robot.torsoOffset), "cameraCapture/Rots100.csv");
    motion(:,4) = runningBounce(t, 3/8, 0.0640);
    saveInput("camera_run_designedBounce_15cycles", rigidTransform(motion, robot.torsoOffset), ...
        "cameraCapture/Rots100.csv, z from runningBounce");
end
