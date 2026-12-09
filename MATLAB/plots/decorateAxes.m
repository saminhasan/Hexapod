function decorateAxes(ax, titleText, yLabel)
    % title, y label, time on x, grid and box
    title(ax, titleText);
    ylabel(ax, yLabel);
    xlabel(ax, 'Time (s)');
    grid(ax, 'on');
    box(ax, 'on');
end
