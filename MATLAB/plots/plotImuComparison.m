function fig = plotImuComparison(L, name, names)
    % two torso IMUs against each other: specific force left, rate right, r and rmse in each title. Drawn hidden
    %   L       from alignImu (a hexapod run) or compareImu (a simulation)      name    figure title
    %   names   what L.measured and L.predicted are, for the legend
    channels = {'a_x (up)', 'a_y', 'a_z (out)', '\omega_x (up)', '\omega_y', '\omega_z (out)'};
    units = {'m/s^2', 'm/s^2', 'm/s^2', 'deg/s', 'deg/s', 'deg/s'};
    fig = figure('Name', "IMU " + name, 'NumberTitle', 'off', 'Visible', 'off', 'Position', [50 50 1400 800]);
    tl = tiledlayout(3, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    title(tl, name, 'Interpreter', 'none');
    ax = gobjects(1, 6);
    for k = 1:6
        ax(k) = nexttile(2*mod(k-1, 3) + 1 + (k > 3)); hold(ax(k), 'on');
        plot(ax(k), L.t, L.measured(:,k), 'Color', [0 .45 .74]);
        plot(ax(k), L.t, L.predicted(:,k), '--', 'Color', [.85 .33 .1]);
        title(ax(k), sprintf('%s | r %.3f | rmse %.2f', channels{k}, L.r(k), L.rmse(k)));
        ylabel(ax(k), units{k}); xlabel(ax(k), 'time since PLAY (s)'); grid(ax(k), 'on'); box(ax(k), 'on');
    end
    legend(ax(1), names);
    linkaxes(ax, 'x');
end
