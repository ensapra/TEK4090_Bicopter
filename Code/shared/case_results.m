function [result,figs] = case_results(trials,c,bank,kind,label,folder)
% Summarise a run and write its files. Simulation files start with the label.
[summary,limits] = summarize_results(trials,c);
result = struct('kind',string(kind),'label',string(label),'config',c,'controllers',{bank},'trials',{trials},'summary',summary,'limits',limits);
limited = summary(~summary.Unlimited,:);
groups = findgroups(limited.Frequency);
spread = splitapply(@(v) max(v)-min(v),limited.VoltageMean,groups);
result.batteryComparable = all(summary.BatteryStable) && all(spread <= c.criteria.maxVoltageSpread);
interrupted = strcmp(kind,'hardware') && any(~summary.Completed | summary.Fault < 0);
if interrupted
    % An aborted sweep does not establish a maximum reliable frequency.
    result.limits.MaxReliableCycleHz(:) = NaN;
    result.limits.MaxReliableTransitionsPerSecond(:) = NaN;
end
prefix = '';
if strcmp(kind,'simulation'), prefix = [char(label) '_']; end
writetable(summary,fullfile(folder,[prefix 'summary.csv']));
save(fullfile(folder,[prefix 'results.mat']),'result','-v7.3');
if interrupted
    fprintf('Hardware sweep interrupted at %.4g Hz. Maximum reliable frequency unavailable.\n',summary.Frequency(end));
else
    disp(limits);
end
figs = gobjects(0);
try
    figs = plot_results(result,folder);
catch problem
    % Preserve the hardware stop diagnostic even if a plot is closed.
    if ~interrupted, rethrow(problem); end
    warning('bicopter:PartialPlot','Partial data saved. Plot failed: %s',problem.message);
end
end
function [summary,limits] = summarize_results(trials,c)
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
end
