function [t,metrics] = trial_data(rows,c,trial)
names = {'Time','RunID','TrialTime','Reference','Angle','GyroRate','RawControl','AppliedControl','PWM_R','PWM_L','Voltage','Status','Saturated','AccelAngle','GyroBias','Mode','Frequency','BuildID'};
if ndims(rows) == 3, rows = reshape(rows,18,[])'; end
t = array2table(rows,'VariableNames',names);
t.SOC = interp1(c.battery.socVoltage,c.battery.socFraction,t.Voltage,'linear',NaN);
valid = isfinite(t.SOC);
t.SOC(valid) = max(0,min(1,t.SOC(valid)));
t.Error = t.Reference-t.Angle;
metrics = struct();
if nargin == 3, trial.data = t; metrics = evaluate_trial(trial,c); end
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
    if isempty(ix), continue; end
    target = c.reference.amplitude*(1-2*mod(round(edges(j)/halfPeriod),2));
    err = t.Angle(ix)-target;
    lastOutside = find(abs(err) > c.criteria.tolerance,1,'last');
    firstSettled = 1;
    if ~isempty(lastOutside), firstSettled = lastOutside+1; end
    complete = t.TrialTime(ix(end)) >= edges(j)+halfPeriod-1.5*c.Ts;
    continuous = all(diff(t.TrialTime(ix)) <= 1.5*c.Ts);
    if firstSettled <= numel(ix)
        dwell = t.TrialTime(ix(end))-t.TrialTime(ix(firstSettled))+c.Ts;
        passed(j) = complete && continuous && dwell >= c.criteria.dwell-1e-8;
        if passed(j), settling(j) = t.TrialTime(ix(firstSettled))-edges(j); end
    end
    overshoot(j) = max(0,max(sign(target)*err))/(2*c.reference.amplitude)*100;
    tail = t.TrialTime(ix) >= edges(j)+halfPeriod-c.criteria.dwell;
    if any(tail), steady(j) = mean(abs(err(tail))); end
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
m.voltageStart = t.Voltage(1);
m.voltageEnd = t.Voltage(end);
m.voltageMean = mean(t.Voltage);
m.voltageDrop = max(t.Voltage)-min(t.Voltage);
m.batteryStable = m.voltageDrop <= c.criteria.maxVoltageSpread;
m.missedFraction = sum(max(0,round(diff(t.Time)/c.Ts)-1))/max(1,round((t.Time(end)-t.Time(1))/c.Ts));
m.fault = min([0;t.Status]);
m.completed = t.TrialTime(end) >= trial.duration-1.5*c.Ts && all(t.Status == 2);
m.timingErrorFraction = 0;
if isfield(trial,'hostDuration'), m.timingErrorFraction = abs(trial.hostDuration-trial.duration)/trial.duration; end
m.timingValid = m.timingErrorFraction <= c.criteria.maxTimingError;
m.reliable = m.completed && m.timingValid && m.transitionFraction >= c.criteria.requiredTransitionFraction && m.missedFraction <= c.criteria.maxMissedFraction;
m.transitions = table(edges',passed,settling,overshoot,steady,'VariableNames',{'Start','Settled','SettlingTime','OvershootPercent','SteadyError'});
end

