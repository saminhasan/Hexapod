% startup.m: puts the code on the path (not old/, output/, recordings/ or build files), Simulink's build files in .simcache/
root = fileparts(mfilename("fullpath"));
p = strsplit(genpath(root), pathsep);
p = p(~contains(p, filesep + ["old" "output" "papers" "recordings" ".simcache" ".vscode"]));
addpath(strjoin(p, pathsep));
cache = fullfile(root, '.simcache');
if ~strcmp(Simulink.fileGenControl('get', 'CacheFolder'), cache)
    Simulink.fileGenControl('set', 'CacheFolder', cache, 'CodeGenFolder', cache, 'createDir', true);
end
shareMATLABSession()
