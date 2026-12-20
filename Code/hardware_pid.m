function result = hardware_pid(c)
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
% Edit shared/bicopter_config.m for reference, gains and rig settings.
% No arguments: one PID cycle. "full" or a supplied config runs the sweep.
shortRun = nargin == 0;
if shortRun || isequal(c,"full") || isequal(c,'full')
    c = bicopter_config();
elseif ~isstruct(c)
    error('bicopter:PIDMode','Use hardware_pid, hardware_pid("full"), or a config struct.');
end
if shortRun
    c.reference.sweepFrequencies = c.reference.sweepFrequencies(1);
    c.reference.cycles = 1;
    c.reference.warmupCycles = 0;
    c.reference.repeats = 1;
end
result = run_case(c,1,true,shortRun);
end
