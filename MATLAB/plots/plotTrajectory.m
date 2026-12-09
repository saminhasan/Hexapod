function plotTrajectory(trajectories, labels, figureName)
    % one or more motions overlaid, translations left, rotations right, legend when there is more than one
    %   trajectories    [t x y z Rx Ry Rz] or a cell array of them (s, m, rad)
    %   labels          one per trajectory; figureName (default 'Trajectory')
    if ~iscell(trajectories), trajectories = {trajectories}; end
    if nargin < 2 || isempty(labels), labels = {}; elseif ~iscell(labels), labels = {labels}; end
    if nargin < 3 || isempty(figureName), figureName = 'Trajectory'; end
    n = numel(trajectories);
    assert(isempty(labels) || numel(labels) == n, 'plotTrajectory:Labels', 'got %d trajectories but %d labels', n, numel(labels))
    assert(all(cellfun(@(x) size(x, 2) == 7, trajectories)), 'plotTrajectory:Size', 'trajectories must be N x 7')

    interpreters = {'defaultAxesTickLabelInterpreter', 'defaultTextInterpreter', 'defaultLegendInterpreter'};
    previous = cellfun(@(p) get(groot, p), interpreters, 'UniformOutput', false);
    cellfun(@(p) set(groot, p, 'latex'), interpreters);
    restore = onCleanup(@() cellfun(@(p, v) set(groot, p, v), interpreters, previous));
    panels = {      % tile, column, title, y label, in degrees
        1, 2, 'Position $x$', 'Position $[\mathrm{m}]$', false
        3, 3, 'Position $y$', 'Position $[\mathrm{m}]$', false
        5, 4, 'Position $z$', 'Position $[\mathrm{m}]$', false
        2, 5, 'Roll $\phi$', 'Angle $[^\circ]$', true
        4, 6, 'Pitch $\theta$', 'Angle $[^\circ]$', true
        6, 7, 'Yaw $\psi$', 'Angle $[^\circ]$', true};
    f = figure('Name', figureName, 'NumberTitle', 'off');
    f.Theme = 'light';
    tl = tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, 'Pose vs Time');
    ax = gobjects(1, size(panels, 1));
    first = gobjects(1, n);
    for i = 1:size(panels, 1)
        [tile, col, titleText, yLabel, degrees] = panels{i,:};
        ax(i) = nexttile(tile); hold(ax(i), 'on');
        for k = 1:n
            y = trajectories{k}(:,col);
            if degrees, y = rad2deg(y); end
            h = plot(ax(i), trajectories{k}(:,1), y, 'LineWidth', 1.2);
            if i == 1, first(k) = h; end
        end
        decorateAxes(ax(i), titleText, yLabel);
    end
    if n > 1 && ~isempty(labels)
        lg = legend(first, labels); lg.Layout.Tile = 'north'; lg.Orientation = 'horizontal';
    end
    linkaxes(ax, 'x');
end
