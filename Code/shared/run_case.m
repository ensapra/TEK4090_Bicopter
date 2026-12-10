function result = run_case(c,method,hardware)
c.sim.method = method;
c.sim.frequency = c.reference.frequencies(1);
bank = design_controllers(c);
kind = 'simulation';
if hardware, kind = 'hardware'; end
label = [kind '_' char(c.methods(method))];
cache = fullfile(c.output,['latest_' label '.mat']);

scenarios = 1;
ideals = false;
if ~hardware, scenarios = 1:size(c.sim.scenarios,1); ideals = [false true]; end
trials = cell(1,numel(c.reference.frequencies)*c.reference.repeats*numel(scenarios)*numel(ideals));
index = 0;
for f = c.reference.frequencies
    for rep = 1:c.reference.repeats
        for sc = scenarios
            for ideal = ideals
                index = index+1;
                if hardware
                    trials{index} = hardware_session(c,method,f,rep,c.reference.cycles/f);
                    if ~isfolder(c.output), mkdir(c.output); end
                    completed = trials(1:index);
                    save(fullfile(c.output,['checkpoint_' label '.mat']),'c','bank','completed','-v7.3');
                    if trials{index}.terminalStatus < 0 || ~trials{index}.metrics.completed
                        case_results(completed,c,bank,kind,label);
                    end
                    if trials{index}.terminalStatus == -2
                        stopped = trials{index}.data(end,:);
                        error('bicopter:AngleLimit','Angle stop: estimated %.2f deg at %.2f s (limit +/-%.1f deg). Both PWM outputs are off. Partial data saved in %s.',rad2deg(stopped.Angle),stopped.TrialTime,rad2deg(c.safety.angle),c.output);
                    elseif trials{index}.terminalStatus < 0 || ~trials{index}.metrics.completed
                        error('bicopter:HardwareStopped','Run stopped (status %g). Partial data saved in %s.',trials{index}.terminalStatus,c.output);
                    end
                else
                    trials{index} = simulate_trial(c,method,f,rep,sc,ideal);
                end
            end
        end
    end
    fprintf('%s: %.3f cycle Hz, %d/%d trials\n',c.methods(method),f,index,numel(trials));
end
result = case_results(trials,c,bank,kind,label);
save(cache,'result','-v7.3');
if hardware && ~result.batteryComparable, warning('Battery variation exceeds the configured limit. Repeat matched-voltage runs before comparing controllers.'); end
compare_saved_cases(c,bank,kind);
end

function compare_saved_cases(c,bank,kind)
trials = {};
expected = c;
expected.sim.method = 1;
expected.sim.frequency = expected.reference.frequencies(1);
for j = 1:3
    file = fullfile(c.output,['latest_' kind '_' char(c.methods(j)) '.mat']);
    if ~isfile(file), return; end
    loaded = load(file,'result');
    candidate = loaded.result.config;
    candidate.sim.method = 1;
    candidate.sim.frequency = expected.sim.frequency;
    candidate.pid = expected.pid;
    candidate.lqr = expected.lqr;
    candidate.hinf = expected.hinf;
    candidate.hardware = expected.hardware;
    candidate.output = expected.output;
    if ~isequaln(candidate,expected), return; end
    bank{j} = loaded.result.controllers{j};
    trials = [trials loaded.result.trials];
end
for j = 1:3
    file = fullfile(c.output,['latest_' kind '_' char(c.methods(j)) '.mat']);
    loaded = load(file,'result');
    field = lower(char(c.methods(j)));
    c.(field) = loaded.result.config.(field);
end
comparison = case_results(trials,c,bank,kind,[kind '_comparison']);
if strcmp(kind,'hardware') && ~comparison.batteryComparable, warning('The three hardware cases have unmatched battery voltage. Repeat comparable-charge blocks before ranking controllers.'); end
fprintf('Three-controller comparison: %s\n',comparison.folder);
end

function result = case_results(trials,c,bank,kind,label)
[summary,limits,screen] = summarize_results(trials,c);
result = struct('kind',string(kind),'config',c,'controllers',{bank},'trials',{trials},'summary',summary,'limits',limits,'screen',screen);
result.recommendedFrequencies = screen.Frequency(screen.AllTrialsReliable & ~screen.AllControllersSaturate)';
result.batteryComparable = all(summary.BatteryStable) && all(screen.VoltageSpread <= c.criteria.maxVoltageSpread);
result.folder = save_results(result,c,label);
save(fullfile(result.folder,'results.mat'),'result','-v7.3');
disp(limits);
plot_results(result);
end
function [summary,limits,screen] = summarize_results(trials,c)
rows = cell(numel(trials),19);
for j = 1:numel(trials)
    q = trials{j};
    m = q.metrics;
    rows(j,:) = {q.method,q.frequency,q.repeat,q.scenario,q.unlimited,m.reliable,m.transitionFraction,m.settlingTime,m.overshootPercent,rad2deg(m.rmse),rad2deg(m.steadyError),m.saturationFraction,m.voltageMean,m.voltageDrop,m.batteryStable,m.missedFraction,m.timingErrorFraction,m.fault,m.completed};
end
summary = cell2table(rows,'VariableNames',{'Method','Frequency','Repeat','Scenario','Unlimited','Reliable','SettledFraction','SettlingTime','OvershootPercent','RMSE_deg','SteadyError_deg','SaturationFraction','VoltageMean','VoltageDrop','BatteryStable','MissedFraction','TimingErrorFraction','Fault','Completed'});
methods = c.methods(ismember(c.methods,unique(summary.Method)));
limits = table(methods',zeros(numel(methods),1),zeros(numel(methods),1),'VariableNames',{'Method','MaxReliableCycleHz','MaxReliableTransitionsPerSecond'});
freqs = unique(summary.Frequency)';
screen = table(freqs',false(numel(freqs),1),false(numel(freqs),1),false(numel(freqs),1),zeros(numel(freqs),1),false(numel(freqs),1),'VariableNames',{'Frequency','AllControllersSaturate','IdealActuatorHelps','TrackingDiffers','VoltageSpread','AllTrialsReliable'});
for j = 1:numel(methods)
    good = false(size(freqs));
    for k = 1:numel(freqs)
        ix = summary.Method == methods(j) & summary.Frequency == freqs(k) & ~summary.Unlimited;
        good(k) = any(ix) && all(summary.Reliable(ix));
    end
    last = find(cumprod(double(good)),1,'last');
    if ~isempty(last), limits.MaxReliableCycleHz(j) = freqs(last); end
end
limits.MaxReliableTransitionsPerSecond = 2*limits.MaxReliableCycleHz;
for k = 1:numel(freqs)
    fractions = nan(1,numel(methods));
    rmses = nan(1,numel(methods));
    passed = false(1,numel(methods));
    idealPassed = false(1,numel(methods));
    for j = 1:numel(methods)
        ix = summary.Method == methods(j) & summary.Frequency == freqs(k) & ~summary.Unlimited;
        fractions(j) = mean(summary.SaturationFraction(ix),'omitnan');
        rmses(j) = mean(summary.RMSE_deg(ix),'omitnan');
        passed(j) = any(ix) && all(summary.Reliable(ix));
        ix = summary.Method == methods(j) & summary.Frequency == freqs(k) & summary.Unlimited;
        idealPassed(j) = any(ix) && all(summary.Reliable(ix));
    end
    screen.AllControllersSaturate(k) = all(fractions > c.criteria.maxSaturationFraction);
    screen.IdealActuatorHelps(k) = any(idealPassed & ~passed);
    screen.TrackingDiffers(k) = numel(methods) > 1 && any(passed) && (~all(passed) || max(rmses)-min(rmses) > 0.2);
    screen.AllTrialsReliable(k) = all(passed);
    ix = summary.Frequency == freqs(k) & ~summary.Unlimited;
    screen.VoltageSpread(k) = max(summary.VoltageMean(ix))-min(summary.VoltageMean(ix));
end
end

function folder = save_results(result,c,label)
if ~isfolder(c.output), mkdir(c.output); end
folder = tempname(c.output);
[~,suffix] = fileparts(folder);
folder = fullfile(c.output,[char(datetime('now','Format','yyyyMMdd_HHmmss')) '_' label '_' suffix]);
mkdir(folder);
writetable(result.summary,fullfile(folder,'summary.csv'));
fprintf('Saved results in %s\n',folder);
end
