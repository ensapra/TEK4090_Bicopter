function result = compare_simulate(c)
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
% Run both controllers with the same settings and show only the comparison.
if nargin == 0, c = bicopter_config(); end
before = findall(groot,'Type','figure');
visibility = get(groot,'DefaultFigureVisible');
restore = onCleanup(@() set(groot,'DefaultFigureVisible',visibility));
set(groot,'DefaultFigureVisible','off');
simulate_pid(c);
simulate_lqr(c);
close(setdiff(findall(groot,'Type','figure'),before));
clear restore
result = save_simulation_comparison(c);
end
