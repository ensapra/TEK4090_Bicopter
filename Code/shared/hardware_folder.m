function folder = hardware_folder(c,label)
if ~isfolder(c.output), mkdir(c.output); end
[~,suffix] = fileparts(tempname(c.output));
folder = fullfile(c.output,[char(datetime('now','Format','yyyyMMdd_HHmmss')) '_' label '_' suffix]);
mkdir(folder);
fprintf('Saving hardware results in %s\n',folder);
end
