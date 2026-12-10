function result = simulate_hinf(c)
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
% Edit shared/bicopter_config.m for reference, gains and rig settings.
if nargin == 0, c = bicopter_config(); end
result = run_case(c,3,false);
end
