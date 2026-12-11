function folder = exportReference(ref, bounds)
    % writes a checked reference to its own new folder, output/references/<name>_<yyyyMMdd_HHmmss>/. Nothing there is ever
    % overwritten. Refuses unless every limit passed. If a folder already holds the same crank angles, nothing is
    % written and that folder comes back
    %   <folder>_qRef.csv       for the firmware: N x 6 crank angles (rad), one row per 1 ms tick, no header
    %   <folder>_poseRef.csv    the platform pose those angles give: N x 6 [x y z Rx Ry Rz] from home (m, rad), same rows
    %   info.json               what it is and the limits it was checked against
    %   ref     referenceTrajectory;  bounds  its boundsCheck
    assert(bounds.pass, 'exportReference:Bounds', '%s breaks a limit, not exported', ref.source);
    root = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'output', 'references');
    for f = dir(fullfile(root, '*', '*_qRef.csv')).'
        if jsondecode(fileread(fullfile(f.folder, 'info.json'))).rows ~= size(ref.q, 1), continue, end
        if max(abs(readmatrix(fullfile(f.folder, f.name)) - ref.q), [], 'all') < 1e-9
            folder = f.folder;
            fprintf('already exported, the same angles are in %s\n', folder);
            return
        end
    end

    name = ref.source;
    if ~isempty(ref.cycles), name = sprintf('%s_%dc', name, ref.cycles); end
    if ~isempty(ref.piece), name = sprintf('%s_%gto%gs', name, ref.piece); end
    name = strrep(name, '.', 'p') + "_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
    folder = char(fullfile(root, name));
    mkdir(folder);
    writematrix(ref.q, fullfile(folder, name + "_qRef.csv"));
    writematrix(ref.x, fullfile(folder, name + "_poseRef.csv"));
    info = struct('source', ref.source, 'cycles', ref.cycles, 'pieceS', ref.piece, 'rows', size(ref.q, 1), ...
        'rateHz', round(1/(ref.t(2) - ref.t(1))), 'rampTimeS', ref.rampTime, 'qRef', 'q1..q6 crank angles (rad)', ...
        'poseRef', 'x y z (m) Rx Ry Rz (rad, XYZ Euler) of the platform origin from home', ...
        'averagePositionM', mean(ref.platform(:,2:4)), 'limits', table2struct(bounds.limits(:, {'name', 'worst', 'allowed'})));
    writelines(jsonencode(info, 'PrettyPrint', true), fullfile(folder, 'info.json'));
    fprintf('exported to %s\n', folder);
end
