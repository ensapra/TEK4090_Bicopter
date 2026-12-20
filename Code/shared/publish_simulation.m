function out = publish_simulation(c,writeFiles,obsolete)
% Write a finished run to a staging folder, then move it into results/simulation.
% An error while writing leaves the previous files untouched.
folder = fullfile(c.output,'simulation');
stage = fullfile(c.output,'simulation_new');
if isfolder(stage)
    rmdir(stage,'s');
end
mkdir(stage);
cleanup = onCleanup(@() remove_stage(stage));
out = writeFiles(stage);
if ~isfolder(folder)
    mkdir(folder);
end
if nargin > 2 && ~isempty(dir(fullfile(folder,obsolete)))
    delete(fullfile(folder,obsolete));
end
movefile(fullfile(stage,'*'),folder,'f');
fprintf('Updated %s\n',folder);
end
function remove_stage(stage)
if isfolder(stage)
    rmdir(stage,'s');
end
end
