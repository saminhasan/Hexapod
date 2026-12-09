function fig = plotDynamicsCheck(name, result)
    % six crank torques of one model: Newton-Euler and Lagrange, and when simulated, Simscape and the torque the
    % requested motion would need
    %   name    model name      result  one entry of runDynamicsCheck's results
    fig = figure('Name', [name ' inverse dynamics'], 'NumberTitle', 'off', 'Position', [100 100 1200 760], 'Color', 'w');
    tiles = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    simulated = isfield(result, 'achieved');
    if simulated
        ne = result.achieved; la = result.achievedLagrange;
        subtitle(tiles, 'inverse dynamics on the achieved motion; gray: the requested motion');
    else
        ne = result.command; la = result.commandLagrange;
        subtitle(tiles, 'requested motion, inverse dynamics only');
    end
    title(tiles, [name ' | crank torque (N m)'], 'Interpreter', 'none');
    ax = gobjects(6, 1);
    for k = 1:6
        ax(k) = nexttile(tiles); hold(ax(k), 'on');
        if simulated
            plot(ax(k), result.command.t, result.command.tau(:,k), 'Color', [.72 .72 .72], 'DisplayName', 'requested motion');
            plot(ax(k), result.simTime, result.simTau(:,k), 'k-', 'LineWidth', 1, 'DisplayName', 'Simscape');
        end
        plot(ax(k), la.t, la.tau(:,k), 'Color', [0 .35 .75], 'LineWidth', 1.2, 'DisplayName', 'Lagrange');
        plot(ax(k), ne.t, ne.tau(:,k), '--', 'Color', [.85 .25 .08], 'LineWidth', 1, 'DisplayName', 'Newton-Euler');
        title(ax(k), sprintf('Motor %d', k));
        xlabel(ax(k), 'Time (s)'); ylabel(ax(k), 'Crank torque (N m)'); grid(ax(k), 'on');
    end
    linkaxes(ax, 'x');
    lg = legend(ax(1), 'Location', 'northoutside', 'Orientation', 'horizontal');
    lg.Layout.Tile = 'north';
end
