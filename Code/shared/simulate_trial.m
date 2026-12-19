function trial = simulate_trial(c,method,frequency,repeat,scenario,unlimited)
if nargin < 6, unlimited = false; end
rng(c.seed+1000*repeat+100*scenario+round(100*frequency),'twister');
[~,p,A,B,C,D,aw] = design_controllers(c);
if unlimited, p.min = -1e6; p.max = 1e6; end
model = c.model;
if ~isempty(c.sim.plants), model = c.sim.plants(scenario); end
[Ad,Bd,x] = plant_model(model,c.Ts);
s = target_step();
duration = c.reference.cycles/frequency;
cmd = [1 method frequency c.reference.amplitude duration 0 0 0];
if method == 4, cmd(7) = c.identification.amplitude; end
s = calibrate_simulation(c,x,s,cmd,p,A,B,C,D,aw);
cmd(8) = 1;
n = round(duration/c.Ts);
rows = zeros(n,18);
truth = zeros(n,numel(x));
reason = ""; started = tic;
for k = 1:n
    voltage = c.battery.nominal;
    if c.sim.voltageEnabled, voltage = c.battery.start+(c.battery.end-c.battery.start)*(k-1)/max(1,n-1); end
    [accel,gyro] = simulated_sensors(x,c);
    [s,~,row] = target_step(s,accel,gyro,simulated_adc_value(voltage,c),cmd,1,p,A,B,C,D,aw);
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
trial.method = "IDENTIFICATION";
if method <= numel(c.methods), trial.method = c.methods(method); end
trial.frequency = frequency;
trial.repeat = repeat;
trial.scenario = scenario;
trial.unlimited = unlimited;
trial.source = "simulation";
trial.duration = duration;
trial.stopReason = reason;
trial.truth = truth;
[trial.data,trial.metrics] = trial_data(rows,c,trial);
if rows(end,12) < 0
    warning('Bicopter:SimulationStopped','%s simulation stopped at %g Hz, %.2f s into the trial: %s. Trial marked failed.',trial.method,frequency,rows(end,3),reason);
end
end


