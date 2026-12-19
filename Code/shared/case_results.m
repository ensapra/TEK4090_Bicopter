function result = case_results(trials,c,bank,kind,label,folder)
% Summarise a run and write its files. Simulation files start with the label.
[summary,limits,screen] = summarize_results(trials,c);
result = struct('kind',string(kind),'label',string(label),'config',c,'controllers',{bank},'trials',{trials},'summary',summary,'limits',limits,'screen',screen);
result.recommendedFrequencies = screen.Frequency(screen.AllTrialsReliable & ~screen.AllControllersSaturate)';
result.batteryComparable = all(summary.BatteryStable) && all(screen.VoltageSpread <= c.criteria.maxVoltageSpread);
prefix = '';
if strcmp(kind,'simulation'), prefix = [char(label) '_']; end
writetable(summary,fullfile(folder,[prefix 'summary.csv']));
save(fullfile(folder,[prefix 'results.mat']),'result','-v7.3');
disp(limits);
plot_results(result,folder);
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
