function reproduce_paper()
% Rebuild all numerical evidence used by Report/bicopter_paper.tex.
% From the repository root:
% addpath('Code');
% reproduce_paper
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
c = bicopter_config();
visibility = get(groot,'DefaultFigureVisible');
cleanup = onCleanup(@() set(groot,'DefaultFigureVisible',visibility));
set(groot,'DefaultFigureVisible','off');
compare_simulate(c);
simulate_gain_study(c);
simulate_validation_study(c);
fprintf('Paper simulations regenerated with settings %s.\n',settings_key(c));
end
