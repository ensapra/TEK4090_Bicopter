function result = save_simulation(trials,c,bank,label)
% Replace the stored run for this label and refresh the PID/LQR comparison.
if any(cellfun(@(t) any(t.data.Status(end) == [-5 -8]),trials))
    error('Bicopter:IncompleteSimulation','%s did not run to completion. The previous files in results/simulation were kept.',label);
end
if startsWith(label,'original_')
    result = publish_simulation(c,@(stage) case_results(trials,c,bank,'simulation',label,stage));
    return
end
matched = false; key = '';
result = publish_simulation(c,@write_run,'comparison_*');
other = char(c.methods(c.methods ~= label));
if ~matched
    warning('Bicopter:NoComparison','The saved %s run is missing or used other settings, so the old comparison was removed. Run simulate_%s to rebuild it; the paper will not compile until then.',other,lower(other));
    return
end
study = fullfile(c.output,'simulation','gain_study_numbers.tex');
if ~isfile(study) || ~contains(fileread(study),['{' key '}'])
    warning('Bicopter:OldGainStudy','The gain study is missing or used other settings. Run simulate_gain_study before compiling the paper.');
end

    function r = write_run(stage)
        r = case_results(trials,c,bank,'simulation',label,stage);
        files = fullfile(c.output,'simulation',strcat(cellstr(c.methods),'_results.mat'));
        files{c.methods == label} = fullfile(stage,[label '_results.mat']);
        [both,merged,banks] = matching_cases(files,c,bank);
        matched = ~isempty(both);
        if ~matched, return; end
        key = settings_key(merged);
        comparison = case_results(both,merged,banks,'simulation','comparison',stage);
        write_numbers(fullfile(stage,'comparison_numbers.tex'),'sim',comparison_numbers(comparison,key));
    end
end

function v = comparison_numbers(r,key)
% Values quoted in the paper, from the first repeat and scenario with PWM limits.
c = r.config; v.Settings = key;
f3 = @(x) number_text('%.3f',x); f2 = @(x) number_text('%.2f',x); f0 = @(x) number_text('%.0f',x);
grid = c.reference.sweepFrequencies;
v.GridStart = f3(grid(1)); v.GridStep = f3(grid(2)-grid(1)); v.GridLast = f0(numel(grid)-1);
for method = c.methods
    t = r.trials(cellfun(@(q) q.method == method && ~q.unlimited && q.repeat == 1 && q.scenario == 1,r.trials));
    m = cellfun(@(q) q.metrics,t); f = cellfun(@(q) q.frequency,t);
    last = m(end); tr = last.transitions;
    if last.reliable, error('Bicopter:NoBracket','%s has no failing stage, so the paper values cannot be written. Widen c.reference.sweepFrequencies.',method); end
    passHz = NaN; slowest = NaN;
    if numel(t) > 1
        passHz = f(end-1);
        slowest = max(m(end-1).transitions.SettlingTime);
    end
    n = [upper(extractBefore(char(method),2)) lower(extractAfter(char(method),1))];
    v.([n 'Stages']) = f0(numel(t));
    v.([n 'LastPass']) = f3(passHz);
    v.([n 'FirstFail']) = f3(f(end));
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
% Settings shown in the parameter table and the actuator estimate.
g = @(x) strjoin(compose('%g',x),', '); % Two values mean one per motor.
v.Inertia = g(c.model.inertia); v.Arm = g(c.model.arm); v.Damping = g(c.model.damping);
v.ThrustSlope = g(c.model.thrustPerPWM); v.MotorTau = g(c.model.motorTau); v.SampleTime = g(c.Ts);
v.Gravity = g(c.model.gravity); v.RestAngle = g(rad2deg(c.model.restAngle));
v.Stiffness = f2(c.model.gravity/c.model.inertia);
v.Amplitude = g(rad2deg(c.reference.amplitude)); v.Cycles = g(c.reference.cycles);
v.PwmBase = g(c.motor.base); v.PwmTrim = g(c.motor.trim); v.PwmLow = g(c.motor.min); v.PwmHigh = g(c.motor.max);
v.FusionTau = g(c.sensor.fusionTau); v.RateTau = g(c.sensor.rateTau); v.PidRateTau = g(c.pid.rateTau);
v.Voltage = g(c.battery.nominal);
v.Kp = g(c.pid.Kp); v.Ki = g(c.pid.Ki); v.Kd = g(c.pid.Kd);
v.Q = strjoin(compose('%g',diag(c.lqr.Q)'),','); v.R = g(c.lqr.R);
gu = c.model.arm*mean(c.model.thrustPerPWM)/c.model.inertia; umax = c.motor.max-c.motor.min; amax = gu*umax;
tbb = 2*sqrt(2*c.reference.amplitude/amax);
v.InputGain = g(gu); v.MaxCommand = g(umax); v.MaxAcceleration = f2(amax);
v.BangTime = f3(tbb); v.BangLimit = f2(1/(2*(tbb+c.criteria.dwell)));
end
