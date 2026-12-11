function makeInputs()
    % input files of this dataset: the steady running runPose.m finds in each participant's Run recording (how:
    % notes.md), sternum motion -> platform motion. Run it again after changing the extraction
    here = fileparts(mfilename('fullpath'));
    run(fullfile(here, '..', '..', 'startup.m'));
    addpath(here);
    cleanup = onCleanup(@() rmpath(here));
    robot = hexapodRobot();
    for person = ["EELM_36C" "KHLN_34D"]
        [t, pose, stages, acc, bodyRate] = runPose(person);
        close(gcf);
        R = eul2rotm(deg2rad(pose(:,[6 4 5])), 'ZXY');          % pose: x y z (m), roll pitch yaw (deg)
        name = sprintf('multiplanar_%s_run_%.0fspm', person, stages.stepsPerMinute(stages.stage == "run 1"));
        saveInput(name, sensorToPlatform(t, pose(:,1:3), R, robot.imu.position), ...
            sprintf('multiplanar_movements, runPose("%s")', person), robot.imu.position, [acc, bodyRate]);
    end
end
