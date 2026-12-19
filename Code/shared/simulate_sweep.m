function trials = simulate_sweep(c,method,repeat,scenario,unlimited)
% Run frequency stages on one calibrated controller and plant trajectory.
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
cmd(8)=1; elapsed=0; trials=cell(1,numel(freqs)); started=tic;
for j=1:numel(freqs)
    stageStart=elapsed;
    f=freqs(j); duration=c.reference.cycles/f; cmd(3)=f; cmd(6)=duration;
    n=stageSamples(j); rows=zeros(n,18); truth=zeros(n,numel(x)); reason="";
    for q=1:n
        voltage=c.battery.nominal;
        if c.sim.voltageEnabled, voltage=c.battery.start+(c.battery.end-c.battery.start)*min(1,elapsed/totalDuration); end
        [a,w]=simulated_sensors(x,c);
        [s,~,row]=target_step(s,a,w,simulated_adc_value(voltage,c),cmd,1,p,A,B,C,D,aw);
        rows(q,:)=row; truth(q,:)=x'; rows(q,3)=(q-1)*c.Ts; % stage-local time
        gain=(voltage/c.battery.nominal)^c.battery.exponent;
        disturbance=c.sim.disturbancePWM*sin(2*pi*0.37*elapsed);
        x=Ad*x+Bd*[gain*row(8)+disturbance;1]; elapsed=elapsed+c.Ts;
        [rows(q,12),reason]=simulation_stop(row(12),x(1),started,c.sim.timeout,c);
        if rows(q,12)~=2, rows=rows(1:q,:); truth=truth(1:q,:); break; end
    end
    tr.method="IDENTIFICATION"; if method<=numel(c.methods), tr.method=c.methods(method); end
    tr.frequency=f; tr.repeat=repeat; tr.scenario=scenario; tr.unlimited=unlimited;
    tr.source="simulation"; tr.duration=duration; tr.sweepStart=stageStart;
    tr.stage=j; tr.truth=truth; tr.stopReason=reason; [tr.data,tr.metrics]=trial_data(rows,c,tr);
    trials{j}=tr;
    if rows(end,12)<0
        warning('Bicopter:SimulationStopped','%s simulation stopped at %g Hz, %.2f s into the stage: %s. Stage marked failed.',tr.method,f,rows(end,3),reason);
    end
    if ~tr.metrics.reliable, trials=trials(1:j); break; end
end
end
