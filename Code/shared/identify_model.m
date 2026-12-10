function [c,report] = identify_model(input,c)
if nargin == 0, input = bicopter_config(); end
if isstruct(input) && isfield(input,'model')
    simulationOnly = true;
    if nargin > 1, simulationOnly = c; end
    c = input;
    input = run_identification(c,simulationOnly);
elseif nargin < 2
    c = bicopter_config();
end
if ischar(input) || isstring(input), loaded = load(input,'trial'); trial = loaded.trial; else, trial = input; end
t = trial.data(trial.data.Status == 2,:);
if height(t) < 4, error('bicopter:IdentificationData','Not enough active samples to fit and validate the model.'); end
n = height(t);
split = floor(0.65*n);
y = [t.Angle t.GyroRate];
u = t.AppliedControl.*(t.Voltage/c.battery.nominal).^c.battery.exponent;
scale = max(std(y(1:split,:),0,1),[deg2rad(1) deg2rad(2)]);
guess = log([c.model.damping/c.model.inertia c.model.arm*c.model.thrustPerPWM/c.model.inertia c.model.motorTau]);
cost = @(q) fit_cost(q,u(1:split),y(1:split,:),scale,c.Ts);
options = optimset('Display','off','MaxIter',1000,'MaxFunEvals',3000,'TolX',1e-7,'TolFun',1e-7);
[q,value,exitflag] = fminsearch(cost,guess,options);
parameters = exp(q);
predicted = predict(parameters,u,y(1,:),c.Ts);
validation = split+1:n;
denominator = norm(y(validation,1)-mean(y(validation,1)));
fitPercent = 100*(1-norm(y(validation,1)-predicted(validation,1))/max(eps,denominator));
report = struct('dampingRate',parameters(1),'angularGain',parameters(2),'motorTau',parameters(3),'fitPercent',fitPercent,'objective',value,'exitflag',exitflag,'trainingSamples',split,'validationSamples',n-split,'validationRMSE_deg',rad2deg(sqrt(mean((predicted(validation,1)-y(validation,1)).^2))));
report.validated = exitflag > 0 && fitPercent >= 60 && parameters(3) < 1 && parameters(3) > c.Ts/4;
c.model.damping = parameters(1)*c.model.inertia;
c.model.thrustPerPWM = parameters(2)*c.model.inertia/c.model.arm;
c.model.motorTau = parameters(3);
c.model.identified = report.validated && isfield(trial,'source') && trial.source == "hardware";
report.source = "unspecified";
if isfield(trial,'source'), report.source = trial.source; end
c.model.source = "Grey-box fit of b/I, L*kPWM/I and motor lag; inertia remains an assumed/measured value";
if ~isfolder(c.output), mkdir(c.output); end
save(fullfile(c.output,'identified_config.mat'),'c','report');
disp(report);
if ~report.validated, warning('Held-out validation failed. Inspect alignment, IMU signs, excitation and model before hardware comparison.'); end
figure('Name','Model validation');
plot(t.TrialTime,rad2deg(y(:,1)),t.TrialTime,rad2deg(predicted(:,1)));
xline(t.TrialTime(split),'--','Validation starts');
xlabel('Time (s)'); ylabel('Angle (deg)'); legend('Measured','Model'); grid on;
end

function cost = fit_cost(q,u,y,scale,dt)
params = exp(q);
if any(~isfinite(params)) || any(params < [1e-4 1e-5 dt/10]) || any(params > [20 10 2]), cost = 1e12; return; end
yp = predict(params,u,y(1,:),dt);
residual = (yp-y)./scale;
cost = mean(residual.^2,'all');
end

function y = predict(params,u,initial,dt)
a = [0 1 0;0 -params(1) params(2);0 0 -1/params(3)];
m = expm([a [0;0;1/params(3)];zeros(1,4)]*dt);
x = [initial(:);0];
y = zeros(numel(u),2);
for k = 1:numel(u)
    y(k,:) = x(1:2)';
    x = m(1:3,1:3)*x+m(1:3,4)*u(k);
end
end

function trial = run_identification(c,simulationOnly)
if nargin < 1, c = bicopter_config(); end
if nargin < 2, simulationOnly = true; end
if simulationOnly
    local = c;
    local.reference.cycles = 2;
    local.reference.warmupCycles = 1;
    trial = simulate_trial(local,4,2/c.identification.duration,1,1,false);
else
    trial = hardware_session(c,4,c.reference.frequencies(1),1,c.identification.duration,c.identification.amplitude);
end
if ~isfolder(c.output), mkdir(c.output); end
file = fullfile(c.output,['identification_' char(datetime('now','Format','yyyyMMdd_HHmmss')) '.mat']);
save(file,'trial','c');
writetable(trial.data,strrep(file,'.mat','.csv'));
fprintf('Identification data saved to %s\n',file);
if trial.metrics.fault < 0, warning('Identification hit a safety stop. Data saved; reduce excitation and inspect before another run.'); end
figure('Name','Identification data');
tiledlayout(3,1);
nexttile; plot(trial.data.TrialTime,rad2deg(trial.data.Angle)); ylabel('Angle (deg)'); grid on;
nexttile; plot(trial.data.TrialTime,trial.data.AppliedControl); ylabel('Differential PWM'); grid on;
nexttile; plot(trial.data.TrialTime,trial.data.Voltage); ylabel('Battery (V)'); xlabel('Time (s)'); grid on;
end

