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
% One lag stands for both motors. The last value is the rest angle.
m = c.model;
tau = mean(m.motorTau);
if isempty(m.motorTau), tau = c.Ts; end
guess = [log([m.dampingRate mean(m.angularGain) max(m.stiffness,1e-3) tau]) m.restAngle];
cost = @(q) fit_cost(q,u(1:split),y(1:split,:),scale,c.Ts);
options = optimset('Display','off','MaxIter',1000,'MaxFunEvals',3000,'TolX',1e-7,'TolFun',1e-7);
[q,value,exitflag] = fminsearch(cost,guess,options);
parameters = [exp(q(1:4)) q(5)];
predicted = predict(parameters,u,y(1,:),c.Ts);
validation = split+1:n;
denominator = norm(y(validation,1)-mean(y(validation,1)));
fitPercent = 100*(1-norm(y(validation,1)-predicted(validation,1))/max(eps,denominator));
report = struct('dampingRate',parameters(1),'angularGain',parameters(2),'stiffness',parameters(3),'motorTau',parameters(4),'restAngle',parameters(5),'fitPercent',fitPercent,'objective',value,'exitflag',exitflag,'trainingSamples',split,'validationSamples',n-split,'validationRMSE_deg',rad2deg(sqrt(mean((predicted(validation,1)-y(validation,1)).^2))));
report.validated = exitflag > 0 && fitPercent >= 60 && parameters(4) < 1 && parameters(4) > c.Ts/4;
c.model.dampingRate = parameters(1);
c.model.angularGain = parameters(2);
c.model.stiffness = parameters(3);
c.model.motorTau = parameters(4);
c.model.restAngle = parameters(5);
c.model.identified = report.validated && isfield(trial,'source') && trial.source == "hardware";
report.source = "unspecified";
if isfield(trial,'source'), report.source = trial.source; end
c.model.source = "Grey-box fit of damping rate, angular gain, stiffness, rest angle and one actuator lag";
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
params = [exp(q(1:4)) q(5)];
if any(~isfinite(params)) || any(params < [1e-4 1e-5 1e-6 dt/10 -0.5]) || any(params > [20 10 1000 10 0.5]), cost = 1e12; return; end
yp = predict(params,u,y(1,:),dt);
residual = (yp-y)./scale;
cost = mean(residual.^2,'all');
end

function y = predict(params,u,initial,dt)
model = struct('dampingRate',params(1),'angularGain',params(2),'stiffness',params(3),'motorTau',params(4),'restAngle',params(5));
[A,B] = plant_model(model,dt);
x = [initial(:);0];
y = zeros(numel(u),2);
for k = 1:numel(u)
    y(k,:) = x(1:2)';
    x = A*x+B*[u(k);1];
end
end

function trial = run_identification(c,simulationOnly)
if nargin < 1, c = bicopter_config(); end
if nargin < 2, simulationOnly = true; end
if simulationOnly
    local = c;
    local.reference.cycles = 2;
    local.reference.warmupCycles = 1;
    trial = simulate_identification(local);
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

function trial = simulate_identification(c)
% Generate one synthetic identification record with the shared controller.
duration = c.identification.duration;
frequency = c.reference.cycles/duration;
rng(c.seed+1100+round(100*frequency),'twister');
[~,p,A,B,C,D,aw] = design_controllers(c);
model = c.model;
if ~isempty(c.sim.plants), model = c.sim.plants(1); end
[Ad,Bd,x] = plant_model(model,c.Ts);
cmd = [1 4 frequency c.reference.amplitude duration 0 c.identification.amplitude 0];
s = calibrate_simulation(c,x,target_step(),cmd,p,A,B,C,D,aw);
cmd(8) = 1;
n = round(duration/c.Ts);
rows = zeros(n,18);
truth = zeros(n,numel(x));
reason = "";
started = tic;
for k = 1:n
    voltage = c.battery.nominal;
    if c.sim.voltageEnabled
        voltage = c.battery.start+(c.battery.end-c.battery.start)*(k-1)/max(1,n-1);
    end
    [accel,gyro] = simulated_sensors(x,c);
    adc = simulated_adc_value(voltage,c);
    [s,~,row] = target_step(s,accel,gyro,adc,cmd,1,p,A,B,C,D,aw);
    rows(k,:) = row;
    truth(k,:) = x';
    gain = (voltage/c.battery.nominal)^c.battery.exponent;
    disturbance = c.sim.disturbancePWM*sin(2*pi*0.37*(k-1)*c.Ts);
    x = Ad*x+Bd*[gain*row(8)+disturbance;1];
    [rows(k,12),reason] = simulation_stop(row(12),x(1),started,c.sim.timeout,c);
    if rows(k,12) ~= 2
        rows = rows(1:k,:);
        truth = truth(1:k,:);
        break
    end
end
trial = struct('method',"IDENTIFICATION",'frequency',frequency,'repeat',1, ...
    'scenario',1,'unlimited',false,'source',"simulation",'duration',duration, ...
    'stopReason',reason,'truth',truth);
[trial.data,trial.metrics] = trial_data(rows,c,trial);
if rows(end,12) < 0
    warning('Bicopter:SimulationStopped','Identification simulation stopped at %.2f s: %s.',rows(end,3),reason);
end
end

