function [trials,c,bank] = matching_cases(files,c,bank)
% Combine one saved run per controller. Empty trials mean a run is missing
% or used different settings. Each run keeps its own controller tuning.
trials = {};
merged = c; all = {};
for j = 1:numel(files)
    if ~isfile(files{j}), return; end
    loaded = load(files{j},'result');
    saved = loaded.result.config;
    field = lower(char(c.methods(j)));
    merged.(field) = saved.(field);
    saved.pid = c.pid; saved.lqr = c.lqr;
    if ~strcmp(settings_key(saved),settings_key(c)), return; end
    bank{j} = loaded.result.controllers{j};
    all = [all loaded.result.trials]; %#ok<AGROW>
end
trials = all; c = merged;
end
