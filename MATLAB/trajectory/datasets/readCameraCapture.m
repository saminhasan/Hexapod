function motion = readCameraCapture(cycles)
    % the camera-captured running cycle (input/cameraCapture/Rots100.csv, filtered; Rots_raw.csv is the raw one):
    % z and rotations, x and y stay 0, repeated and splined to 1 kHz
    %   cycles  repeats of the captured cycle
    %   motion  [t x y z Rx Ry Rz] (s, m, rad)
    data = table2array(readtable(fullfile(datasetFolder('cameraCapture'), 'Rots100.csv'), 'CommentStyle', '#'));
    ts = mean(diff(data(:,1)));
    tEnd = (data(end,1) + ts)*cycles - ts;
    raw = zeros(height(data)*cycles, 7);
    raw(:,1) = (0:ts:tEnd)';
    raw(:,4:7) = repmat(data(:,4:7) - mean(data(:,4:7), 1), cycles, 1);
    raw(:,5:7) = deg2rad(raw(:,5:7));
    raw(:,6) = raw(:,6) - mean(raw(:,6));
    t = (0:1e-3:tEnd)';
    motion = [t, spline(raw(:,1), raw(:,2:7)', t')'];
end
