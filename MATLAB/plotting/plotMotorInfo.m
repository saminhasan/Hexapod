function plotMotorInfo(simOut, ref, robot)
    % crank torque/speed/power peaks (and motor current), torque vs speed, time and angle against the actuator
    % limits, and commanded vs simulated angle. Everything at the crank, like inverseDynamics and the check
    colors = lines(6);
    labels = arrayfun(@(i) sprintf('Motor %d', i), 1:6, 'UniformOutput', false);

    [simTime, data] = getSimSignal(simOut, 'motorData', 24); % per motor: q qd qdd tau, crank side
    q = data(:,1:4:21);
    qd = data(:,2:4:22);
    tau = data(:,4:4:24);

    maxTau = max(abs(tau), [], 'all');
    fprintf('cranks in the sim: peak torque %.1f Nm (%.1f A at the motor), peak speed %.2f rad/s, peak power %.0f W\n', ...
        maxTau, maxTau/robot.motor.N/robot.motor.Kt, max(abs(qd), [], 'all'), max(abs(tau.*qd), [], 'all'));

    limits = [robot.motor.peakTorque, robot.motor.ratedTorque];
    plotTorqueVs(qd, tau, colors, labels, 'Crank Speed (rad/s)', 'Crank Torque (Nm) vs Crank Speed (rad/s)', limits);
    plotTorqueVs(repmat(simTime, 1, 6), tau, colors, labels, 'Time (s)', 'Crank Torque (Nm) vs Time (s)', limits);
    plotTorqueVs(rad2deg(q), tau, colors, labels, 'Crank Angle (deg)', 'Crank Torque (Nm) vs Crank Angle (deg)', limits);

    figure('Name', 'Joint Angles vs Motor Thetas', 'NumberTitle', 'off');
    tiledlayout(3, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    ax = gobjects(1, 6);
    for i = 1:6
        ax(i) = nexttile;
        hold(ax(i), 'on');
        hCmd = plot(ax(i), ref.t, rad2deg(ref.q(:,i)), 'k--', 'LineWidth', 1.2);
        hSim = plot(ax(i), simTime, rad2deg(q(:,i)), 'b', 'LineWidth', 1.2);
        decorateAxes(ax(i), sprintf('Joint %d', i), 'Angle (deg)');
    end
    lg = legend([hCmd hSim], {'Commanded', 'Simscape'});
    lg.Layout.Tile = 'north';
    lg.Orientation = 'horizontal';
    linkaxes(ax, 'x');
end
