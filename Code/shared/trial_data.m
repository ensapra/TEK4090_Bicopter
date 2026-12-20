function [t,metrics] = trial_data(rows,c,trial)
names = {'Time','TrialTime','Reference','Angle','GyroRate','RawControl','AppliedControl','PWM_R','PWM_L','Status','Saturated'};
t = array2table(rows,'VariableNames',names);
t.Error = t.Reference-t.Angle;
metrics = struct();
if nargin == 3
    trial.data = t;
    metrics = evaluate_trial(trial,c);
end
end
function m = evaluate_trial(trial,c)
t = trial.data;
halfPeriod = 1/(2*trial.frequency);
startTime = 2*c.reference.warmupCycles*halfPeriod;
use = t.TrialTime >= startTime-1e-8 & t.Status == 2;
edges = (2*c.reference.warmupCycles:2*c.reference.cycles-1)*halfPeriod;
settling = nan(numel(edges),1);
overshoot = nan(numel(edges),1);
steady = nan(numel(edges),1);
passed = false(numel(edges),1);
for j = 1:numel(edges)
    ix = find(t.TrialTime >= edges(j)-1e-8 & t.TrialTime < edges(j)+halfPeriod-1e-8 & t.Status == 2);
    if isempty(ix)
        continue;
    end
    target = c.reference.amplitude*(1-2*mod(round(edges(j)/halfPeriod),2));
    err = t.Angle(ix)-target;
    lastOutside = find(abs(err) > c.criteria.tolerance,1,'last');
    firstSettled = 1;
    if ~isempty(lastOutside)
        firstSettled = lastOutside+1;
    end
    complete = t.TrialTime(ix(end)) >= edges(j)+halfPeriod-1.5*c.Ts;
    continuous = all(diff(t.TrialTime(ix)) <= 1.5*c.Ts);
    if firstSettled <= numel(ix)
        dwell = t.TrialTime(ix(end))-t.TrialTime(ix(firstSettled))+c.Ts;
        passed(j) = complete && continuous && dwell >= c.criteria.dwell-1e-8;
        if passed(j)
            settling(j) = t.TrialTime(ix(firstSettled))-edges(j);
        end
    end
    overshoot(j) = max(0,max(sign(target)*err))/(2*c.reference.amplitude)*100;
    tail = t.TrialTime(ix) >= edges(j)+halfPeriod-c.criteria.dwell;
    if any(tail)
        steady(j) = mean(abs(err(tail)));
    end
end
m.transitionFraction = mean(passed);
m.settlingTime = mean(settling,'omitnan');
m.overshootPercent = max(overshoot,[],'omitnan');
m.steadyError = mean(steady,'omitnan');
m.rmse = NaN;
m.saturationFraction = NaN;
if any(use)
    m.rmse = sqrt(mean(t.Error(use).^2));
    m.saturationFraction = mean(t.Saturated(use));
end
m.missedFraction = sum(max(0,round(diff(t.Time)/c.Ts)-1))/max(1,round((t.Time(end)-t.Time(1))/c.Ts));
m.fault = min([0;t.Status]);
m.completed = t.TrialTime(end) >= trial.duration-1.5*c.Ts && all(t.Status == 2);
m.reliable = m.completed && m.transitionFraction >= c.criteria.requiredTransitionFraction && m.missedFraction <= c.criteria.maxMissedFraction;
m.transitions = table(edges',passed,settling,overshoot,steady,'VariableNames',{'Start','Settled','SettlingTime','OvershootPercent','SteadyError'});
end
