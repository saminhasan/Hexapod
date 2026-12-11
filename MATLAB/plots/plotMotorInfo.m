function plotMotorInfo(run, ref, robot)
    % a run's crank speed against its limit and, when it has torque (sims), torque against speed, time and angle with the
    % peak and rated lines; the peaks printed; then the crank angles against the reference. Everything at the crank
    %   run     readSimulation or readHexapodRun        ref   referenceTrajectory
    M = run.motor;
    colors = lines(6);
    labels = arrayfun(@(i) sprintf('Motor %d', i), 1:6, 'UniformOutput', false);
    rpm = 30/pi;
    fastest = max(abs(M.qd), [], 'all');
    fprintf('cranks: peak speed %.2f rad/s (%.0f rpm) of %.4g (%.0f rpm)\n', fastest, fastest*rpm, ...
        robot.motor.maxSpeed, robot.motor.maxSpeed*rpm);
    speedLine = {robot.motor.maxSpeed, sprintf('limit %.4g rad/s = %.0f rpm', robot.motor.maxSpeed, robot.motor.maxSpeed*rpm), 'r'};
    againstLimits(repmat(M.t, 1, 6), M.qd, colors, labels, 'Time (s)', 'Crank Speed (rad/s)', speedLine);
    if isfield(M, 'tau')
        peak = max(abs(M.tau), [], 'all');
        average = sqrt(max(trapz(M.t, M.tau.^2))/(M.t(end) - M.t(1)));      % rms over time, the sims step unevenly
        fprintf('        peak torque %.1f N m of %.4g (%.1f A at the motor), rms %.1f of %.4g, peak power %.0f W\n', peak, ...
            robot.motor.peakTorque, peak/robot.motor.N/robot.motor.Kt, average, robot.motor.ratedTorque, max(abs(M.tau.*M.qd), [], 'all'));
        torqueLines = {robot.motor.peakTorque, 'peak', 'r'; robot.motor.ratedTorque, 'rated (rms)', 'g'};
        ax = againstLimits(M.qd, M.tau, colors, labels, 'Crank Speed (rad/s)', 'Crank Torque (N m)', torqueLines);
        xline(ax, [-1 1]*robot.motor.maxSpeed, '-r', 'speed limit', 'HandleVisibility', 'off');
        againstLimits(repmat(M.t, 1, 6), M.tau, colors, labels, 'Time (s)', 'Crank Torque (N m)', torqueLines);
        againstLimits(rad2deg(M.q), M.tau, colors, labels, 'Crank Angle (deg)', 'Crank Torque (N m)', torqueLines);
    end
    figure('Name', 'Crank Angles: reference and run', 'NumberTitle', 'off');
    tiledlayout(3, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    ax = gobjects(1, 6);
    for i = 1:6
        ax(i) = nexttile; hold(ax(i), 'on');
        hRef = plot(ax(i), ref.t, rad2deg(ref.q(:,i)), 'k--', 'LineWidth', 1.2);
        hRun = plot(ax(i), M.t, rad2deg(M.q(:,i)), 'b', 'LineWidth', 1.2);
        decorateAxes(ax(i), labels{i}, 'Angle (deg)');
    end
    lg = legend([hRef hRun], {'reference', 'run'}); lg.Layout.Tile = 'north'; lg.Orientation = 'horizontal';
    linkaxes(ax, 'x');
end

function ax = againstLimits(x, y, colors, labels, xLabel, yLabel, lines)
    % six motors' y against x (one column each) with lines at +- each limit: rows of {value, label, colour}
    name = [yLabel ' vs ' xLabel];
    figure('Name', name, 'NumberTitle', 'off');
    ax = axes; hold(ax, 'on');
    h = gobjects(1, 6);
    for i = 1:6, h(i) = plot(ax, x(:,i), y(:,i), 'Color', colors(i,:)); end
    for i = 1:size(lines, 1)
        yline(ax, lines{i,1}, ['-' lines{i,3}], lines{i,2}, 'HandleVisibility', 'off', 'LabelVerticalAlignment', 'top');
        yline(ax, -lines{i,1}, ['-' lines{i,3}], lines{i,2}, 'HandleVisibility', 'off', 'LabelVerticalAlignment', 'bottom');
    end
    legend(ax, h, labels, 'Location', 'northwest');
    xlabel(ax, xLabel); ylabel(ax, yLabel); title(ax, name);
    grid(ax, 'on'); box(ax, 'on');
end
