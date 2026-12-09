function file = exportQRef(ref, bounds, name)
    % writes ref.q for the firmware: output/qRef/<name>.csv (6 crank angles in rad, one row per 1 ms tick, no
    % header) and <name>.json describing it. Refuses unless the bounds check passed. If a file there already holds
    % the same angles, under any name, nothing is written and that file comes back; a file with this name but other
    % angles is kept and reported (file comes back empty)
    %   ref     referenceTrajectory;  bounds  its boundsCheck
    %   name    default <source>_<cycles>c (sine_15c), or the source with anything but letters, digits and _
    %           as _ (lll2_IMU_Lateral_Throw_34D)
    assert(bounds.pass, 'exportQRef:Bounds', '%s failed the bounds check, not written', ref.source);
    if nargin < 3 || isempty(name)
        name = regexprep(ref.source, '[^A-Za-z0-9_]+', '_');
        if ~isempty(ref.cycles), name = sprintf('%s_%dc', name, ref.cycles); end
    end
    name = char(name);
    folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'output', 'qRef');
    if ~isfolder(folder), mkdir(folder); end
    for f = dir(fullfile(folder, '*.csv')).'        % the same angles under another name (e.g. synth_3Hz): no copy
        other = readmatrix(fullfile(f.folder, f.name));
        if isequal(size(other), size(ref.q)) && max(abs(other - ref.q), [], 'all') < 1e-9
            file = fullfile(f.folder, f.name);
            fprintf('%s already holds these angles, not written again\n', file);
            return
        end
    end
    file = fullfile(folder, [name '.csv']);
    tmp = [tempname '.csv'];
    writematrix(ref.q, tmp);
    hash = sha256(tmp);
    if isfile(file)
        same = strcmp(hash, sha256(file));
        delete(tmp);
        if same
            fprintf('%s is already up to date\n', file);
        else
            fprintf('%s already exists with different content, kept it; pass another name to write this one\n', file);
            file = '';
        end
        return
    end
    movefile(tmp, file);

    meta.file = [name '.csv'];
    meta.created = char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss'));
    meta.source = ref.source;
    meta.cycles = ref.cycles;
    meta.rows = size(ref.q, 1);
    meta.rateHz = round(1/(ref.t(2) - ref.t(1)));
    meta.durationS = ref.t(end) - ref.t(1);
    meta.columns = 'q1..q6 crank angles (rad), inverseKinematics order';
    meta.rampTimeS = ref.rampTime;
    meta.bodyToPlatformM = ref.bodyToPlatform(:).';
    meta.centerOffsetM = ref.centerOffset(:).';
    meta.sha256 = hash;
    writelines(jsonencode(meta, 'PrettyPrint', true), fullfile(folder, [name '.json']));
    fprintf('wrote %s\n', file);
end

function hash = sha256(file)
    % SHA-256 of a file's bytes, lowercase hex
    fid = fopen(file, 'r');
    bytes = fread(fid, inf, '*uint8');
    fclose(fid);
    md = java.security.MessageDigest.getInstance('SHA-256');
    hash = lower(reshape(dec2hex(typecast(md.digest(typecast(bytes, 'int8')), 'uint8'))', 1, []));
end
