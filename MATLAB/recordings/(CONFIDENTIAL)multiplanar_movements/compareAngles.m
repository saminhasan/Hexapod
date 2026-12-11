function compareAngles
% COMPAREANGLES  Compares roll and pitch from runPose.m with those from the MATLAB function imufilter.
%   Draws one figure, and prints the mean forward lean and the apparent speed gain of each stage.
%   No files are modified. Execution time: a few minutes.
%
%   Criterion: an error in the lean angle projects part of gravity onto the forward axis, which appears
%   as a constant forward acceleration. At a steady pace, the integrated forward acceleration (apparent
%   speed gain) must remain close to zero.

people = ["EELM_36C", "KHLN_34D"];
fs = 1000;
fig = figure('Name', 'imufilter compared with runPose', 'NumberTitle', 'off', 'Position', [80 60 1300 800]);
theme(fig, 'light');
tabs = uitabgroup(fig);
fprintf('%-18s  mean forward lean (deg)  apparent speed gain (m/s)\n%-18s  imufilter  runPose   imufilter  runPose\n', '', '');
for person = people
    layout = tiledlayout(uitab(tabs, 'Title', person), 3, 1, 'TileSpacing', 'compact');
    title(layout, person, 'Interpreter', 'none');
    xlabel(layout, "Time (s)");
    labels = ["Roll (°), + leans right", "Pitch (°), + leans forward", "Apparent speed gain (m/s)"];
    for k = 3:-1:1
        ax(k) = nexttile(layout, k);
        hold(ax(k), 'on');
        grid(ax(k), 'on');
        ylabel(ax(k), labels(k));
    end
    stage = "run 1";
    [t, pose, ~, acc, bodyRate] = runPose(person);
    close(gcf);                                                   % only the numerical output is required

    % imufilter requires the accelerometer signal with inverted sign and is initialised by its first sample
    f = imufilter('SampleRate', fs, 'ReferenceFrame', 'ENU');
    f(-mean(acc(1:fs,:)), [0 0 0]);
    angles = eulerd(f(-acc, bodyRate), 'ZXY', 'frame');       % rotation order: yaw, roll, pitch

    own = [pose(:,4:5), speedGained(pose(:,4:5), pose(:,6), acc, t)];
    imu = [angles(:,2:3), speedGained(angles(:,2:3), pose(:,6), acc, t)];
    for k = 1:3
        h(1) = plot(ax(k), t(1:10:end), imu(1:10:end,k), 'Color', '#f47230');
        h(2) = plot(ax(k), t(1:10:end), own(1:10:end,k), 'Color', '#257de0');
    end
    fprintf('%-18s  %8.1f  %8.1f   %8.1f  %8.1f\n', person + " " + stage, mean(imu(:,2)), mean(own(:,2)), imu(end,3), own(end,3));
    legend(ax(1), h, ["imufilter", "runPose"], 'Location', 'northeast', 'AutoUpdate', 'off');
    linkaxes(ax, 'x');                                            % the time axes are linked
end
end

function speed = speedGained(rollPitch, yaw, acc, t)
% Integrates the forward acceleration obtained with the given angles
q = quaternion([yaw rollPitch], 'eulerd', 'ZXY', 'frame');
motion = rotatepoint(q, acc) - [0 0 9.80665];
speed = cumtrapz(t, motion(:,1));
end
