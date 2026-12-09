function cmp = plotPlatformInfo(run, ref, robot)
    % platform pose, pose error (after the common delay), velocity and acceleration of a run against the reference;
    % prints the rms errors and delays
    %   run     readSimulation or readHexapodRun        ref   referenceTrajectory
    %   cmp     compareToReference result
    C = [1 0 0; 0 .6 0; 0 0 1];
    xyz = {'X', 'Y', 'Z'};
    rxyz = {'R_x', 'R_y', 'R_z'};
    P = run.platform;
    t = P.t;
    cmp = compareToReference(P, ref);
    xr = interp1(ref.t, [ref.x(:,1:3), unwrap(ref.x(:,4:6), [], 1)], min(max(t, ref.t(1)), ref.t(end)), 'spline');
    ep = 1000*(P.x(:,1:3) - cmp.ref.x(:,1:3));
    er = rad2deg(mod(P.x(:,4:6) - cmp.ref.x(:,4:6) + pi, 2*pi) - pi);

    figure('Name', 'Platform Pose', 'NumberTitle', 'off');
    tiledlayout(3, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    ax = gobjects(1, 6);
    for k = 1:3
        ax(2*k-1) = nexttile(2*k-1); hold(ax(2*k-1), 'on');
        plot(ax(2*k-1), t, xr(:,k), '--', 'Color', C(k,:), 'LineWidth', 1.2);
        plot(ax(2*k-1), t, P.x(:,k), '-', 'Color', C(k,:), 'LineWidth', 1.2);
        decorateAxes(ax(2*k-1), [xyz{k} ' Position (from home)'], 'm');
        ax(2*k) = nexttile(2*k); hold(ax(2*k), 'on');
        plot(ax(2*k), t, rad2deg(xr(:,k+3)), '--', 'Color', C(k,:), 'LineWidth', 1.2);
        plot(ax(2*k), t, rad2deg(P.x(:,k+3)), '-', 'Color', C(k,:), 'LineWidth', 1.2);
        decorateAxes(ax(2*k), rxyz{k}, 'deg');
    end
    hRef = plot(ax(1), NaN, NaN, 'k--', 'LineWidth', 1.2);     % black keys: colour already means the axis
    hRun = plot(ax(1), NaN, NaN, 'k-', 'LineWidth', 1.2);
    lg = legend([hRef hRun], {'reference', 'run'}); lg.Layout.Tile = 'north'; lg.Orientation = 'horizontal';
    linkaxes(ax, 'x');

    figure('Name', 'Platform Pose Error', 'NumberTitle', 'off');
    tl = tiledlayout(3, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    title(tl, sprintf('Platform pose error | reference delayed %.3f ms', 1000*cmp.delay));
    ax = gobjects(1, 6);
    for k = 1:3
        ax(2*k-1) = nexttile(2*k-1);
        plot(ax(2*k-1), t, ep(:,k), 'Color', C(k,:), 'LineWidth', 1.2);
        decorateAxes(ax(2*k-1), sprintf('%s Error | RMS %.4f mm', xyz{k}, cmp.rms.position(k)), 'mm');
        ax(2*k) = nexttile(2*k);
        plot(ax(2*k), t, er(:,k), 'Color', C(k,:), 'LineWidth', 1.2);
        decorateAxes(ax(2*k), sprintf('%s Error | RMS %.4f deg', rxyz{k}, cmp.rms.angle(k)), 'deg');
    end
    linkaxes(ax, 'x');

    rateFigure('Platform Velocity', t, P.v, cmp.ref.v, rad2deg(P.w), rad2deg(cmp.ref.w), C, ...
        strcat(xyz, ' Velocity'), strcat(rxyz, ' Angular Velocity'), {'m/s', 'deg/s'}, []);
    rateFigure('Platform Acceleration', t, P.a, cmp.ref.a, rad2deg(P.alpha), rad2deg(cmp.ref.alpha), C, ...
        strcat(xyz, ' Acceleration'), strcat(rxyz, ' Angular Acceleration'), {'m/s^2', 'deg/s^2'}, robot.g);

    fprintf('\nRMS position error [X Y Z] mm: %.4f  %.4f  %.4f\n', cmp.rms.position);
    fprintf('RMS angular error [Rx Ry Rz] deg: %.4f  %.4f  %.4f\n', cmp.rms.angle);
    fprintf('Delay [X Y Z Rx Ry Rz] ms: %.3f  %.3f  %.3f  %.3f  %.3f  %.3f | reference delayed %.3f\n\n', ...
        1000*cmp.delayAxis, 1000*cmp.delay);
end

function rateFigure(name, t, lin, linRef, ang, angRef, C, linTitles, angTitles, units, g)
    % 3 x 2 tiles, linear left, angular right, run solid, delayed reference dashed; z in g too when g is given
    figure('Name', name, 'NumberTitle', 'off');
    tiledlayout(3, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    ax = gobjects(1, 6);
    for k = 1:3
        ax(2*k-1) = nexttile(2*k-1); hold(ax(2*k-1), 'on');
        plot(ax(2*k-1), t, linRef(:,k), '--', 'Color', C(k,:));
        plot(ax(2*k-1), t, lin(:,k), 'Color', C(k,:), 'LineWidth', 1.2);
        decorateAxes(ax(2*k-1), linTitles{k}, units{1});
        if k == 3 && ~isempty(g)                    % right-hand axis in g, same trace scaled, no line
            yyaxis(ax(5), 'right');
            plot(ax(5), t, lin(:,3)/g, 'LineStyle', 'none', 'HandleVisibility', 'off');
            ylabel(ax(5), 'g'); ax(5).YAxis(2).Color = [0 0 0];
            yyaxis(ax(5), 'left');
        end
        ax(2*k) = nexttile(2*k); hold(ax(2*k), 'on');
        plot(ax(2*k), t, angRef(:,k), '--', 'Color', C(k,:));
        plot(ax(2*k), t, ang(:,k), 'Color', C(k,:), 'LineWidth', 1.2);
        decorateAxes(ax(2*k), angTitles{k}, units{2});
    end
    linkaxes(ax, 'x');
end
