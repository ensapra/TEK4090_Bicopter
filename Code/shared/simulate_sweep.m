function trials = simulate_sweep(c,method,repeat,scenario,unlimited)
% Keep the controller and plant state between frequencies.
if nargin < 5, unlimited = false; end
freqs = c.reference.sweepFrequencies;
rng(c.seed+1000*repeat+100*scenario+round(100*freqs(1)),'twister');
[~,p,A,B,C,D,aw] = design_controllers(c);
if unlimited, p.min=-1e6; p.max=1e6; end
model=c.model;
if ~isempty(c.sim.plants), model=c.sim.plants(scenario); end
[Ad,Bd,x]=plant_model(model,c.Ts);
s=target_step();
stageSamples=ceil(c.reference.cycles./freqs/c.Ts-1e-10);
totalDuration=sum(stageSamples)*c.Ts;
cmd=[1 method freqs(1) c.reference.amplitude totalDuration 0 0 0];
s=calibrate_simulation(c,x,s,cmd,p,A,B,C,D,aw);
cmd(8) = 1;
elapsed = 0;
trials = cell(1,numel(freqs));
started = tic;
name = "IDENTIFICATION";
if method <= numel(c.methods), name = c.methods(method); end
for stage = 1:numel(freqs)
    stageStart = elapsed;
    frequency = freqs(stage);
    duration = c.reference.cycles/frequency;
    cmd(3) = frequency;
    cmd(6) = duration;
    rows = zeros(stageSamples(stage),18);
    truth = zeros(stageSamples(stage),numel(x));
    for sample = 1:stageSamples(stage)
        voltage = c.battery.nominal;
        if c.sim.voltageEnabled
            fraction = min(1,elapsed/totalDuration);
            voltage = c.battery.start+(c.battery.end-c.battery.start)*fraction;
        end
        [accel,gyro] = simulated_sensors(x,c);
        adc = simulated_adc_value(voltage,c);
        [s,~,row] = target_step(s,accel,gyro,adc,cmd,1,p,A,B,C,D,aw);

        truth(sample,:) = x';
        gain = (voltage/c.battery.nominal)^c.battery.exponent;
        disturbance = c.sim.disturbancePWM*sin(2*pi*0.37*elapsed);
        x = Ad*x+Bd*[gain*row(8)+disturbance;1];
        elapsed = elapsed+c.Ts;

        row(3) = (sample-1)*c.Ts;
        [row(12),reason] = simulation_stop(row(12),x(1),started,c.sim.timeout,c);
        rows(sample,:) = row;
        if row(12) ~= 2
            rows = rows(1:sample,:);
            truth = truth(1:sample,:);
            break
        end
    end
    trial = struct('method',name,'frequency',frequency,'repeat',repeat,'scenario',scenario, ...
        'unlimited',unlimited,'source',"simulation",'duration',duration,'sweepStart',stageStart, ...
        'stage',stage,'truth',truth,'stopReason',reason);
    [trial.data,trial.metrics] = trial_data(rows,c,trial);
    trials{stage} = trial;
    if rows(end,12) < 0
        warning('Bicopter:SimulationStopped','%s stopped at %g Hz, %.2f s into the stage: %s.', ...
            name,frequency,rows(end,3),reason);
    end
    if ~trial.metrics.reliable
        trials = trials(1:stage);
        break
    end
end
end
