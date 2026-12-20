function result = run_case(c,method,hardware,shortRun)
if nargin < 4, shortRun = false; end
c.sim.method = method;
c.sim.frequency = c.reference.frequencies(1);
if hardware
    result = run_hardware(hardware_config(c),method,shortRun);
else
    result = run_simulation(c,method);
end
end

function result = run_simulation(c,method)
bank = design_controllers(c);
trials = {};
for rep = 1:c.reference.repeats
    for scenario = 1:max(1,numel(c.sim.plants))
        for unlimited = [false true]
            trials = [trials simulate_sweep(c,method,rep,scenario,unlimited)]; %#ok<AGROW>
        end
    end
    print_progress(c,method,rep,numel(trials));
end
result = save_simulation(trials,c,bank,char(c.methods(method)));
end

function result = run_hardware(c,method,shortRun)
bank = design_controllers(c);
label = ['hardware_' char(c.methods(method))];
if ~isfolder(c.output), mkdir(c.output); end
if shortRun
    % Send a finite duration to the board itself, independent of host timing.
    f = c.reference.sweepFrequencies(1);
    duration = 1/f;
    fprintf('Single cycle: reverse at %.1f s, stop at %.1f s.\n',duration/2,duration);
    label = [label '_short'];
    folder = hardware_folder(c,label);
    trial = hardware_session(c,method,f,1,duration);
    result = case_results({trial},c,bank,'hardware',label,folder);
    if trial.terminalStatus < 0 || ~trial.metrics.completed
        report_stop(trial,c);
    end
    return
end
checkpoint = fullfile(c.output,['checkpoint_' label '.mat']);
completed = {};
for rep = 1:c.reference.repeats
    stages = hardware_session(c,method,[],rep);
    completed = [completed stages]; %#ok<AGROW>
    save(checkpoint,'c','bank','completed','-v7.3');

    last = stages{end};
    if last.terminalStatus < 0 || ~last.metrics.completed
        case_results(completed,c,bank,'hardware',label,hardware_folder(c,label));
        report_stop(last,c);
    end
    print_progress(c,method,rep,numel(completed));
end

result = case_results(completed,c,bank,'hardware',label,hardware_folder(c,label));
save(fullfile(c.output,['latest_' label '.mat']),'result','-v7.3');
if ~result.batteryComparable
    warning('Battery variation exceeds the configured limit. Repeat matched-voltage runs before comparing controllers.');
end
files = fullfile(c.output,strcat('latest_hardware_',cellstr(c.methods),'.mat'));
[trials,c,bank] = matching_cases(files,c,bank);
if isempty(trials), return; end
comparison = case_results(trials,c,bank,'hardware','hardware_comparison',hardware_folder(c,'hardware_comparison'));
if ~comparison.batteryComparable
    warning('The hardware cases have unmatched battery voltage. Repeat comparable-charge blocks before ranking controllers.');
end
end

function report_stop(last,c)
if last.terminalStatus == -2
    stopped = last.data(find(last.data.Status == -2,1,'first'),:);
    error('bicopter:AngleLimit','Angle stop: estimated %.2f deg at %.2f s (limit +/-%.1f deg). Both PWM outputs are off. Partial sweep data saved in %s.', ...
        rad2deg(stopped.Angle),stopped.TrialTime,rad2deg(c.safety.angle),c.output);
elseif last.terminalStatus < 0
    error('bicopter:HardwareStopped','Run stopped (status %g). Partial sweep data saved in %s.',last.terminalStatus,c.output);
else
    error('bicopter:HardwareStopped','Hardware sweep ended unexpectedly. Partial data saved in %s.',c.output);
end
end

function print_progress(c,method,repeat,stages)
fprintf('%s: completed sweep %d/%d (%d stages)\n',c.methods(method),repeat,c.reference.repeats,stages);
end

function folder = hardware_folder(c,label)
if ~isfolder(c.output), mkdir(c.output); end
[~,suffix] = fileparts(tempname(c.output));
folder = fullfile(c.output,[char(datetime('now','Format','yyyyMMdd_HHmmss')) '_' label '_' suffix]);
mkdir(folder);
fprintf('Saving hardware results in %s\n',folder);
end
