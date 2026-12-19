function study = simulate_gain_study(c)
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
% Compare PID, PID with the LQR gains, and LQR over noise seeds and plants.
% Controllers are always designed on the nominal plant.
if nargin == 0, c = bicopter_config(); end
seeds = 1:5;
[plants,plantNames] = plant_variations(c);
nPlants = numel(plants);
bank = design_controllers(c);
K = bank{2}.info.K;
equal = c;
equal.pid.Kp = -K(1); equal.pid.Kd = -K(2); equal.pid.Ki = -K(3);
same = equal; same.pid.rateTau = 0; % Also remove the extra PID rate filter.
names = ["PID";"PID, LQR gains";"LQR";"PID, LQR gains, no extra filter"];
configs = {c,equal,c,same};
methods = [1 1 2 1];

rows = {}; traces = cell(nPlants,numel(seeds)); study.identicalError = 0;
for k = 1:4
    for p = 1:nPlants
        q = configs{k}; q.sim.plants = plants(p);
        for seed = seeds
            trials = simulate_sweep(q,methods(k),seed,1,false);
            m = cellfun(@(t) t.metrics,trials);
            passed = find([m.reliable],1,'last');
            lastPass = NaN; slowest = NaN;
            if ~isempty(passed), lastPass = trials{passed}.frequency; slowest = max(m(passed).transitions.SettlingTime); end
            firstFail = NaN; if ~m(end).reliable, firstFail = trials{end}.frequency; end
            rows(end+1,:) = {names(k),p,seed,lastPass,firstFail,sum(m(end).transitions.Settled),slowest,max([m.overshootPercent]),max([m.saturationFraction]),max([m.missedFraction]),min([m.completed])}; %#ok<AGROW>
            % LQR must match the equal-gain PID once its extra filter is removed.
            trace = cellfun(@(t) [t.data.Angle t.data.RawControl],trials,'UniformOutput',false);
            if k == 3, traces{p,seed} = vertcat(trace{:}); end
            if k == 4
                now = vertcat(trace{:});
                gap = Inf;
                if isequal(size(now),size(traces{p,seed})), gap = max(abs(now-traces{p,seed}),[],'all'); end
                study.identicalError = max(study.identicalError,gap);
            end
        end
        fprintf('%s, %s done\n',names(k),plantNames(p));
    end
end
study.summary = cell2table(rows,'VariableNames',{'Case','Plant','Seed','LastPassHz','FirstFailHz','SettledAtFailure','SlowestSettlingAtLastPass','MaxOvershootPercent','MaxClippedFraction','MissedFraction','Completed'});

% Closed-loop poles and noise-free step from -10 to +10 degrees.
rows = {}; study.poles = cell(4,nPlants); steps = cell(4,nPlants);
for k = 1:4
    bank = design_controllers(configs{k});
    for p = 1:nPlants
        [z,angle] = linear_loop(configs{k},bank{methods(k)},plants(p));
        s = log(z)/c.Ts; s = s(isfinite(s)); [~,order] = sort(-real(s)); s = s(order);
        study.poles{k,p} = s; steps{k,p} = angle;
        err = rad2deg(angle)-10;
        outside = find(abs(err) > 1,1,'last');
        stable = all(abs(z) < 1);
        settle = NaN;
        if stable && outside < numel(err), settle = outside*c.Ts; end
        % Angles the motors can hold against gravity within the PWM limits.
        m = plants(p);
        reach = m.arm*mean(m.thrustPerPWM)*(c.motor.max-c.motor.min)/m.gravity;
        held = rad2deg(m.restAngle+[-reach reach]);
        quiet = configs{k}; quiet.sim.plants = plants(p);
        quiet.sensor.accelNoise = 0; quiet.sensor.gyroNoise = 0;
        trials = simulate_sweep(quiet,methods(k),1,1,false);
        noiseFree = NaN; if ~trials{end}.metrics.reliable, noiseFree = trials{end}.frequency; end
        rows(end+1,:) = {names(k),p,stable,real(s(1)),abs(imag(s(1))),-real(s(1))/abs(s(1)),settle,max(err)/20*100,1/(2*(settle+c.criteria.dwell)),noiseFree,held(1),held(2)}; %#ok<AGROW>
    end
end
study.linear = cell2table(rows,'VariableNames',{'Case','Plant','Stable','SlowPoleReal','SlowPoleImag','SlowPoleDamping','SettlingTime','OvershootPercent','PredictedLimitHz','NoiseFreeFirstFailHz','LowestHeldDeg','HighestHeldDeg'});
study.steps = steps;
study.gains = struct('PID',[c.pid.Kp c.pid.Ki c.pid.Kd],'LQR',[-K(1) -K(3) -K(2)]);
study.plants = plants; study.plantNames = plantNames; study.seeds = seeds; study.config = c;

disp(study.summary); disp(study.linear);
fprintf('Largest LQR difference without the extra filter: %g\n',study.identicalError);
publish_simulation(c,@(stage) write_study(stage,study,names),'gain_study*');
compared = fullfile(c.output,'simulation','comparison_numbers.tex');
if ~isfile(compared) || ~contains(fileread(compared),['{' settings_key(c) '}'])
    warning('Bicopter:OldComparison','The PID/LQR comparison is missing or used other settings. Run simulate_pid and simulate_lqr before compiling the paper.');
end
end

function ok = write_study(folder,study,names)
writetable(study.summary,fullfile(folder,'gain_study_summary.csv'));
writetable(study.linear,fullfile(folder,'gain_study_linear.csv'));
save(fullfile(folder,'gain_study_results.mat'),'study');
write_numbers(fullfile(folder,'gain_study_numbers.tex'),'gain',study_numbers(study,names));
plot_study(study,names,folder);
ok = true;
end

function v = study_numbers(study,names)
% Values quoted in the paper.
c = study.config; s = study.summary; v.Settings = settings_key(c);
f2 = @(x) number_text('%.2f',x); f1 = @(x) number_text('%.1f',x); f3 = @(x) number_text('%.3f',x); f0 = @(x) number_text('%.0f',x);
v.Kp = f1(study.gains.LQR(1)); v.Ki = f1(study.gains.LQR(2)); v.Kd = f1(study.gains.LQR(3));
cases = {'Pid','Equal','Lqr'}; plants = {'','Slow','Fast','Rig'};
for k = 1:3
    for p = 1:4
        ix = s.Case == names(k) & s.Plant == p; l = study.linear(study.linear.Case == names(k) & study.linear.Plant == p,:);
        if any(isnan(s.FirstFailHz(ix))), error('Bicopter:NoBracket','%s has a sweep without a failing stage, so the paper values cannot be written.',names(k)); end
        v.([cases{k} plants{p} 'LastPass']) = span(s.LastPassHz(ix));
        v.([cases{k} plants{p} 'FirstFail']) = span(s.FirstFailHz(ix));
        v.([cases{k} plants{p} 'Estimate']) = f3(l.PredictedLimitHz);
        v.([cases{k} plants{p} 'NoiseFree']) = f3(l.NoiseFreeFirstFailHz);
    end
    l = study.linear(study.linear.Case == names(k) & study.linear.Plant == 1,:);
    v.([cases{k} 'Pole']) = f2(l.SlowPoleReal);
    if l.SlowPoleImag > 0, v.([cases{k} 'Pole']) = [f2(l.SlowPoleReal) '\pm' f2(l.SlowPoleImag) '\mathrm{j}']; end
    v.([cases{k} 'Settling']) = f2(l.SettlingTime); v.([cases{k} 'Overshoot']) = f0(l.OvershootPercent);
    v.([cases{k} 'DampingRatio']) = f2(l.SlowPoleDamping); v.([cases{k} 'TimeConstant']) = f1(-1/l.SlowPoleReal);
    v.([cases{k} 'Period']) = f1(2*pi/l.SlowPoleImag);
end
first = s.FirstFailHz(s.Case == names(3) & s.Plant == 1); quiet = study.linear.NoiseFreeFirstFailHz(study.linear.Case == names(3) & study.linear.Plant == 1);
v.LqrEarlySeeds = f0(sum(first < quiet-1e-9));
v.LqrEarlySteps = f0(round((quiet-min(first))/diff(c.reference.sweepFrequencies(1:2))));
first = s.FirstFailHz(s.Case == names(1) & s.Plant == 2);
v.PidSlowEarliest = f3(min(first)); v.PidSlowEarliestSeeds = f0(sum(abs(first-min(first)) < 1e-9));
% Swing after the slower-plant step response first stays in the band.
err = rad2deg(study.steps{1,2})-rad2deg(c.reference.amplitude);
settling = study.linear.SettlingTime(study.linear.Case == names(1) & study.linear.Plant == 2);
swing = NaN; swingTime = NaN;
if isfinite(settling)
    start = round(settling/c.Ts);
    tail = err(start+1:end);
    turn = find(tail*sign(err(start)) < 0,1);
    if isempty(turn), turn = 1; end % No swing to the other side.
    [swing,at] = max(abs(tail(turn:end)));
    swingTime = (start+turn+at-2)*c.Ts;
end
v.PidSlowSettling = f1(settling); v.PidSlowSwing = f2(swing); v.PidSlowSwingTime = f1(swingTime);
v.Seeds = f0(numel(study.seeds));
end

function text = span(x)
text = number_text('%.3f',min(x));
if any(isnan(x)) && ~all(isnan(x)), text = ['none--' number_text('%.3f',max(x))]; return; end
if max(x)-min(x) > 1e-9, text = sprintf('%.3f--%.3f',min(x),max(x)); end
end

function [z,angle] = linear_loop(c,d,model)
% Sampled loop: arm, motor lags, angle fusion, gyro filter and controller.
[Ap,Bp] = plant_model(model,c.Ts);
nx = size(Ap,1);
n = size(d.A,1);
al = exp(-c.Ts/c.sensor.fusionTau);
be = exp(-c.Ts/c.sensor.rateTau);
H = zeros(2,nx+2); % Estimates from plant and old estimates.
H(1,[1 2 nx+1]) = [1-al al*c.Ts al];
H(2,[2 nx+2]) = [1-be be];
y = [-H zeros(2,n)]; % Error and negative rate at zero reference.
u = [zeros(1,nx+2) d.C]+d.D*y;
A = blkdiag(Ap,zeros(2),d.A);
A(nx+1:nx+2,1:nx+2) = H;
A = A+[Bp(:,1);zeros(2+n,1)]*u+[zeros(nx+2,nx+2+n);d.B*y];
B = [Bp(:,1)*d.D(1);zeros(2,1);d.B(:,1)];
gravity = [Bp(:,2);zeros(2+n,1)];
z = eig(A); % The 10 ms sampling and zero-order hold are included.
angle = NaN(round(120/c.Ts),1);
if any(abs(z) >= 1), return; end
x = (eye(nx+2+n)-A)\(gravity-B*c.reference.amplitude); % At rest on the negative target.
for k = 1:numel(angle)
    angle(k) = x(1);
    x = A*x+B*c.reference.amplitude+gravity;
end
end

function plot_study(study,names,folder)
steps = study.steps;
colors = [0 0.447 0.741;0.494 0.184 0.556;0.85 0.325 0.098]; marks = 'osd'; lines = {'-','-','--'};
fig = figure('Name','Gain study','Position',[100 100 900 330]);
tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
nexttile; hold on;
for k = 1:3, plot((0:numel(steps{k,1})-1)*study.config.Ts,rad2deg(steps{k,1}),lines{k},'Color',colors(k,:),'LineWidth',1.6,'DisplayName',names(k)); end
yline([9 11],'k:','HandleVisibility','off'); xlim([0 30]); ylim([-11 20]); grid on;
xlabel('Time after switch (s)'); ylabel('Angle (deg)'); legend('Location','southeast');
nexttile; hold on;
for k = 1:3
    for p = 1:numel(study.plants)
        v = study.summary.FirstFailHz(study.summary.Case == names(k) & study.summary.Plant == p);
        x = p+(k-2)*0.24+linspace(-0.07,0.07,numel(v));
        h = plot(x,v,marks(k),'Color',colors(k,:),'MarkerFaceColor',colors(k,:),'MarkerSize',5,'DisplayName',names(k));
        if p > 1, h.HandleVisibility = 'off'; end
    end
end
set(gca,'XTick',1:4,'XTickLabel',study.plantNames); xlim([0.5 4.5]); grid on;
top = max(study.summary.FirstFailHz);
if top > 0, ylim([0 1.2*top]); end
ylabel('First failing frequency (Hz)'); legend('Location','north','Orientation','horizontal');
exportgraphics(fig,fullfile(folder,'gain_study.png'),'Resolution',220,'BackgroundColor','white');
savefig(fig,fullfile(folder,'gain_study_plots.fig'));
end
