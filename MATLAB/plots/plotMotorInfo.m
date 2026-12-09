function plotMotorInfo(run, ref, robot)
    % crank angles of a run against the reference; when the run has torque (sims): torque against speed, time and
    % angle with the actuator's peak and rated lines, and the peaks printed. Everything at the crank
    %   run     readSimulation or readHexapodRun        ref   referenceTrajectory
    M = run.motor;
    colors = lines(6);
    labels = arrayfun(@(i) sprintf('Motor %d', i), 1:6, 'UniformOutput', false);
    if isfield(M, 'tau')
        peak = max(abs(M.tau), [], 'all');
        fprintf('cranks: peak torque %.1f N m (%.1f A at the motor), peak speed %.2f rad/s, peak power %.0f W\n', ...
            peak, peak/robot.motor.N/robot.motor.Kt, max(abs(M.qd), [], 'all'), max(abs(M.tau.*M.qd), [], 'all'));
        limits = [robot.motor.peakTorque, robot.motor.ratedTorque];
        torqueAgainst(M.qd, M.tau, colors, labels, 'Crank Speed (rad/s)', limits);
        torqueAgainst(repmat(M.t, 1, 6), M.tau, colors, labels, 'Time (s)', limits);
        torqueAgainst(rad2deg(M.q), M.tau, colors, labels, 'Crank Angle (deg)', limits);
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

function torqueAgainst(x, tau, colors, labels, xLabel, limits)
    % six crank torques against x (one column per motor) with the [peak rated] torque lines
    name = ['Crank Torque (N m) vs ' xLabel];
    figure('Name', name, 'NumberTitle', 'off');
    ax = axes; hold(ax, 'on');
    h = gobjects(1, 6);
    for i = 1:6, h(i) = plot(ax, x(:,i), tau(:,i), 'Color', colors(i,:)); end
    yline(ax, limits(1), '-r', 'peak', 'HandleVisibility', 'off', 'LabelVerticalAlignment', 'top');
    yline(ax, limits(2), '-g', 'rated', 'HandleVisibility', 'off', 'LabelVerticalAlignment', 'top');
    yline(ax, -limits(2), '-g', 'rated', 'HandleVisibility', 'off', 'LabelVerticalAlignment', 'bottom');
    yline(ax, -limits(1), '-r', 'peak', 'HandleVisibility', 'off', 'LabelVerticalAlignment', 'bottom');
    legend(ax, h, labels, 'Location', 'northwest');
    xlabel(ax, xLabel); ylabel(ax, 'Torque (N m)'); title(ax, name);
    grid(ax, 'on'); box(ax, 'on');
end
