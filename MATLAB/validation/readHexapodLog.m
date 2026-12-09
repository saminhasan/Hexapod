function log = readHexapodLog(session)
    % one PC session log (TeensyFirmwire/logs/<session>.jsonl): the feedback stream and the commands sent, parsed
    % once and cached in tempdir (the logs are 40-280 MB)
    %   session         e.g. 'session_20261005T163419'
    %   log.feedback    [t_ns slave uL yL vL uR yR vR playhead]: per slave, commanded (u) and measured (y) angles of
    %                   its left and right motor (deg) and speeds (deg/s); playhead = qRef row being played
    %   log.commands    table(t, msg, value): every command sent except STORE (the qRef upload)
    cache = fullfile(tempdir, 'hexapodLogs', [char(session) '.mat']);
    file = fullfile(datasetFolder('hexapodLogs'), [char(session) '.jsonl']);
    if isfile(cache) && dir(cache).datenum > dir(file).datenum
        log = load(cache);
        return
    end
    txt = fileread(file);
    num = '([-\d.eE+]+)';
    pattern = ['"timestamp_ns": (\d+)[^\n]*?"feedback": \{"slave": (\d), "u_l": ' num ', "y_pos_l": ' num ...
        ', "y_vel_l": ' num ', "u_r": ' num ', "y_pos_r": ' num ', "y_vel_r": ' num ', "playhead": (\d+)\}'];
    tokens = regexp(txt, pattern, 'tokens');
    tokens = [tokens{:}];
    log.feedback = reshape(sscanf(strjoin(tokens, ' '), '%f'), 9, []).';    % sscanf: ~3x faster than str2double
    tokens = regexp(txt, '"kind": "tx", "recorded_ns": \d+, "data": \{"timestamp_ns": (\d+)[^\n]*?"msg": "(?!STORE")(\w+)"([^\n]*)', 'tokens');
    tokens = vertcat(tokens{:});
    value = str2double(regexp(tokens(:,3), '(?<="value": )[-\d.eE+]+', 'match', 'once'));
    log.commands = table(str2double(tokens(:,1)), string(tokens(:,2)), value, 'VariableNames', {'t', 'msg', 'value'});
    if ~isfolder(fileparts(cache)), mkdir(fileparts(cache)); end
    save(cache, '-struct', 'log');
end
