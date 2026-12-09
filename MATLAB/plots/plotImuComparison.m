function fig = plotImuComparison(L, name)
    % measured against predicted torso IMU of one run: specific force left, rate right, r and rmse in each title
    %   L       alignImu result (time since PLAY)       name    run name
    channels = {'a_x (up)', 'a_y', 'a_z (out)', '\omega_x (up)', '\omega_y', '\omega_z (out)'};
    units = {'m/s^2', 'm/s^2', 'm/s^2', 'deg/s', 'deg/s', 'deg/s'};
    fig = figure('Name', "IMU " + name, 'NumberTitle', 'off', 'Visible', 'off', 'Position', [50 50 1400 800]);
    tl = tiledlayout(3, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    title(tl, sprintf('Torso IMU %s | measured vs predicted from the measured crank angles | capture offset %.3f s', ...
        name, L.offset));
    ax = gobjects(1, 6);
    for k = 1:6
        ax(k) = nexttile(2*mod(k-1, 3) + 1 + (k > 3)); hold(ax(k), 'on');
        plot(ax(k), L.t, L.measured(:,k), 'Color', [0 .45 .74]);
        plot(ax(k), L.t, L.predicted(:,k), '--', 'Color', [.85 .33 .1]);
        title(ax(k), sprintf('%s | r %.3f | rmse %.2f', channels{k}, L.r(k), L.rmse(k)));
        ylabel(ax(k), units{k}); xlabel(ax(k), 'time since PLAY (s)'); grid(ax(k), 'on'); box(ax(k), 'on');
    end
    legend(ax(1), {'measured', 'predicted'});
    linkaxes(ax, 'x');
end
