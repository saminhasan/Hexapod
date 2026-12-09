function folder = datasetFolder(name)
    % where each input lives: the IMU datasets under input/imuData/ (ubcv, LLL/dataset1, LLL/dataset2)
    %   name    'cameraCapture', 'ubc', 'lll1', 'lll2', 'hexapodLogs' (PC session logs), 'hexapodImu' (CaptureU)
    here = fileparts(mfilename('fullpath'));
    lll = fullfile(here, 'imuData', 'LLL');
    oct6 = fullfile(getenv('USERPROFILE'), 'OneDrive', 'Desktop', 'oct 6', 'raw');
    switch name
        case 'cameraCapture', folder = fullfile(here, 'cameraCapture');
        case 'ubc',           folder = fullfile(here, 'imuData', 'ubcv', 'IMUData');
        case 'lll1',          folder = fullfile(lll, 'dataset1', '(CONFIDENTIAL)multiplanar_movements');
        case 'lll2',          folder = fullfile(lll, 'dataset2', 'ExemplarBreastTorsoMovements_IMUs');
        case 'hexapodLogs',   folder = fullfile(oct6, 'TeensyFirmwire', 'logs');
        case 'hexapodImu',    folder = fullfile(oct6, 'CaptureU');
        otherwise, error('datasetFolder:Unknown', 'unknown input "%s"', name);
    end
    assert(isfolder(folder), 'datasetFolder:Missing', '%s is not at %s, edit input/datasetFolder.m', name, folder);
end
