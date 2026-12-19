function result = run_case(c,method,hardware)
c.sim.method = method;
c.sim.frequency = c.reference.frequencies(1);
bank = design_controllers(c);
kind = 'simulation';
if hardware, kind = 'hardware'; end
label = [kind '_' char(c.methods(method))];

scenarios = 1;
ideals = false;
if ~hardware, scenarios = 1:max(1,numel(c.sim.plants)); ideals = [false true]; end
trials = {};
index = 0;
for rep = 1:c.reference.repeats
    for sc = scenarios
        for ideal = ideals
            if hardware
                sweepTrials = hardware_session(c,method,[],rep);
            else
                sweepTrials = simulate_sweep(c,method,rep,sc,ideal);
            end
            if ~iscell(sweepTrials), sweepTrials = {sweepTrials}; end
            trials = [trials sweepTrials];
            index = numel(trials);
            if hardware
                if ~isfolder(c.output), mkdir(c.output); end
                completed = trials;
                save(fullfile(c.output,['checkpoint_' label '.mat']),'c','bank','completed','-v7.3');
                last = sweepTrials{end};
                if last.terminalStatus < 0 || ~last.metrics.completed
                    case_results(completed,c,bank,kind,label,hardware_folder(c,label));
                end
                if last.terminalStatus == -2
                    stopped = last.data(end,:);
                    error('bicopter:AngleLimit','Angle stop: estimated %.2f deg at %.2f s (limit +/-%.1f deg). Both PWM outputs are off. Partial sweep data saved in %s.',rad2deg(stopped.Angle),stopped.TrialTime,rad2deg(c.safety.angle),c.output);
                elseif last.terminalStatus < 0
                    error('bicopter:HardwareStopped','Run stopped (status %g). Partial sweep data saved in %s.',last.terminalStatus,c.output);
                elseif ~last.metrics.completed
                    error('bicopter:HardwareStopped','Hardware sweep ended unexpectedly. Partial data saved in %s.',c.output);
                end
            end
        end
    end
    fprintf('%s: completed sweep %d/%d (%d stages)\n',c.methods(method),rep,c.reference.repeats,index);
end
if ~hardware
    result = save_simulation(trials,c,bank,char(c.methods(method)));
    return
end
% Hardware runs keep their own timestamped folders.
result = case_results(trials,c,bank,kind,label,hardware_folder(c,label));
save(fullfile(c.output,['latest_' label '.mat']),'result','-v7.3');
if ~result.batteryComparable, warning('Battery variation exceeds the configured limit. Repeat matched-voltage runs before comparing controllers.'); end
files = fullfile(c.output,strcat('latest_hardware_',cellstr(c.methods),'.mat'));
[trials,c,bank] = matching_cases(files,c,bank);
if isempty(trials), return; end
comparison = case_results(trials,c,bank,kind,'hardware_comparison',hardware_folder(c,'hardware_comparison'));
if ~comparison.batteryComparable, warning('The hardware cases have unmatched battery voltage. Repeat comparable-charge blocks before ranking controllers.'); end
end

function folder = hardware_folder(c,label)
if ~isfolder(c.output), mkdir(c.output); end
[~,suffix] = fileparts(tempname(c.output));
folder = fullfile(c.output,[char(datetime('now','Format','yyyyMMdd_HHmmss')) '_' label '_' suffix]);
mkdir(folder);
fprintf('Saving hardware results in %s\n',folder);
end
