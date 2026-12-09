function fig = plotLoopFolds(tLoop, F, condition, overlay, titleText, channels, units)
    % every loop of every run stacked on the loop clock, coloured by condition, with means/reference on top
    %   tLoop       nRows x 1 time within the loop (s)
    %   F           nRows x 6 x loops;  condition  one per loop ("bra" or "nobra")
    %   overlay     rows of {data (nRows x 6), line style, label}
    %   channels    6 tile titles;  units  one string or 6
    fig = figure('Name', titleText, 'NumberTitle', 'off', 'Position', [50 50 1400 800]);
    tl = tiledlayout(3, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    title(tl, titleText);
    colors = dictionary(["bra" "nobra"], {[.3 .6 .9], [.95 .6 .3]});
    ax = gobjects(1, 6);
    for k = 1:6
        ax(k) = nexttile(k); hold(ax(k), 'on');
        for j = 1:size(F, 3)
            plot(ax(k), tLoop, F(:,k,j), 'Color', [colors{condition(j)} .35], 'HandleVisibility', 'off');
        end
        for j = 1:size(overlay, 1)
            plot(ax(k), tLoop, overlay{j,1}(:,k), overlay{j,2}, 'LineWidth', 1.2, 'DisplayName', overlay{j,3});
        end
        unit = units; if iscell(units), unit = units{k}; end
        title(ax(k), channels{k}); ylabel(ax(k), unit); xlabel(ax(k), 'time in loop (s)');
        grid(ax(k), 'on'); box(ax(k), 'on');
    end
    plot(ax(1), NaN, NaN, 'Color', colors{"bra"}, 'DisplayName', 'loops, bra');
    plot(ax(1), NaN, NaN, 'Color', colors{"nobra"}, 'DisplayName', 'loops, no bra');
    lg = legend(ax(1)); lg.Layout.Tile = 'north'; lg.Orientation = 'horizontal';
    linkaxes(ax, 'x');
end
