function makeInputs()
    % input files of this dataset: every steady stage runPoseExemplar.m finds in the two treadmill recordings (how:
    % notes.md), sternum motion -> platform motion. Run it again after changing the extraction
    here = fileparts(mfilename('fullpath'));
    run(fullfile(here, '..', '..', 'startup.m'));
    addpath(here);
    cleanup = onCleanup(@() rmpath(here));
    robot = hexapodRobot();
    for person = ["BNBY" "RLJM"; "34C" "36D"]
        for stage = ["walk" "run 1" "run 2" "run 3" "run 4"]
            [t, pose, stages, acc, bodyRate] = runPoseExemplar(person(1), stage);
            close(gcf);
            R = eul2rotm(deg2rad(pose(:,[6 4 5])), 'ZXY');      % pose: x y z (m), roll pitch yaw (deg)
            name = sprintf('exemplar_%s_%s_%s_%.0fspm', person, erase(stage, " "), stages.stepsPerMinute(stages.stage == stage));
            saveInput(name, sensorToPlatform(t, pose(:,1:3), R, robot.imu.position), ...
                sprintf('ExemplarBreastTorsoMovements_IMUs, runPoseExemplar("%s", "%s")', person(1), stage), robot.imu.position, [acc, bodyRate]);
        end
    end
end
