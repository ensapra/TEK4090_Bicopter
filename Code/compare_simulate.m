function result = compare_simulate(c)
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
% Run both controllers with the same settings and show only the comparison.
if nargin == 0, c = bicopter_config(); end
before = findall(groot,'Type','figure');
% The saved LQR run may use other settings until it is rerun below.
state = warning('off','Bicopter:NoComparison');
restore = onCleanup(@() warning(state));
simulate_pid(c);
clear restore
simulate_lqr(c);
close(setdiff(findall(groot,'Type','figure'),before));
saved = fullfile(c.output,'simulation','comparison_');
loaded = load([saved 'results.mat'],'result');
result = loaded.result;
openfig([saved 'plots.fig'],'new','visible');
end
