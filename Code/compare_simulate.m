function result = compare_simulate(c)
% Generate the nominal comparison figures and numbers used by the paper.
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
if nargin == 0
    c = bicopter_config();
end
trials = {};
for method = 1:numel(c.methods)
    trials = [trials simulate_sweep(c,method,1)]; %#ok<AGROW>
end
rows = cell(numel(trials),13);
for k = 1:numel(trials)
    t = trials{k};
    m = t.metrics;
    assert(m.completed && m.fault == 0,'A nominal sweep was interrupted.');
    rows(k,:) = {t.method,t.frequency,t.repeat,m.reliable,m.transitionFraction, ...
        m.settlingTime,m.overshootPercent,rad2deg(m.rmse),rad2deg(m.steadyError), ...
        m.saturationFraction,m.missedFraction,m.fault,m.completed};
end
summary = cell2table(rows,'VariableNames',{'Method','Frequency','Repeat','Reliable', ...
    'SettledFraction','SettlingTime','OvershootPercent','RMSE_deg','SteadyError_deg', ...
    'SaturationFraction','MissedFraction','Fault','Completed'});
result = struct('config',c,'trials',{trials},'summary',summary);
publish_simulation(c,@(folder) write_comparison(folder,result),'comparison_*');
end

function ok = write_comparison(folder,result)
writetable(result.summary,fullfile(folder,'comparison_summary.csv'));
write_numbers(fullfile(folder,'comparison_numbers.tex'),'sim',comparison_numbers(result,settings_key(result.config)));
plot_results(result,folder);
ok = true;
end
function v = comparison_numbers(r,key)
% Values quoted in the paper, from the first repeat and scenario with PWM limits.
c = r.config;
v.Settings = key;
f2 = @(x) number_text('%.2f',x);
f0 = @(x) number_text('%.0f',x);
fz = @(x) number_text('%.3g',x);
grid = c.reference.sweepFrequencies;
v.GridStart = fz(grid(1));
v.GridEnd = fz(grid(end));
v.GridLast = f0(numel(grid)-1);
v.GridStep = f0(100*((grid(end)/grid(1))^(1/(numel(grid)-1))-1)); % Percent per stage.
for method = c.methods
    t = r.trials(cellfun(@(q) q.method == method && q.repeat == 1,r.trials));
    m = cellfun(@(q) q.metrics,t);
    f = cellfun(@(q) q.frequency,t);
    last = m(end);
    tr = last.transitions;
    if last.reliable
        error('Bicopter:NoBracket','%s has no failing stage, so the paper values cannot be written. Widen c.reference.sweepFrequencies.',method);
    end
    passHz = NaN;
    slowest = NaN;
    if numel(t) > 1
        passHz = f(end-1);
        slowest = max(m(end-1).transitions.SettlingTime);
    end
    n = [upper(extractBefore(char(method),2)) lower(extractAfter(char(method),1))];
    v.([n 'Stages']) = f0(numel(t));
    v.([n 'LastPass']) = fz(passHz);
    v.([n 'FirstFail']) = fz(f(end));
    v.([n 'Settled']) = f0(sum(tr.Settled));
    v.([n 'Missed']) = f0(sum(~tr.Settled));
    v.([n 'Clipped']) = sprintf('%.3g',100*last.saturationFraction);
    v.([n 'FailDeadline']) = f2(1/(2*f(end))-c.criteria.dwell);
    v.([n 'PassDeadline']) = f2(1/(2*passHz)-c.criteria.dwell);
    v.([n 'Slowest']) = f2(slowest);
    v.([n 'OvershootMin']) = f0(min([m.overshootPercent]));
    v.([n 'OvershootMax']) = f0(max([m.overshootPercent]));
    v.([n 'PwmMin']) = f0(min(cellfun(@(q) min([q.data.PWM_R;q.data.PWM_L]),t)));
    v.([n 'PwmMax']) = f0(max(cellfun(@(q) max([q.data.PWM_R;q.data.PWM_L]),t)));
end
v.Transitions = f0(height(tr));
% Settings shown in the parameter table.
g = @(x) strjoin(compose('%g',x),', ');
v.DampingRate = g(c.model.dampingRate);
v.MotorTau = g(c.model.motorTau);
v.SampleTime = g(c.Ts);
v.Stiffness = f2(c.model.stiffness);
v.Amplitude = g(rad2deg(c.reference.amplitude));
v.Cycles = g(c.reference.cycles);
v.Tolerance = g(rad2deg(c.criteria.tolerance));
v.Dwell = g(c.criteria.dwell);
v.AngleLimit = g(rad2deg(c.safety.angle));
v.PwmBase = g(c.motor.base);
v.PwmTrim = g(c.motor.trim);
v.PwmLow = g(c.motor.min);
v.PwmHigh = g(c.motor.max);
v.FusionTau = g(c.sensor.fusionTau);
v.RateTau = g(c.sensor.rateTau);
v.PidRateTau = g(c.pid.rateTau);
v.Voltage = g(c.voltage);
v.Kp = g(c.pid.Kp);
v.Ki = g(c.pid.Ki);
v.Kd = g(c.pid.Kd);
v.Q = strjoin(compose('%g',diag(c.lqr.Q)'),',');
v.R = g(c.lqr.R);
v.InputGain = g(mean(c.model.angularGain));
end
