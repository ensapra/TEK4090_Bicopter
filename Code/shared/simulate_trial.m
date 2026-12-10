function trial = simulate_trial(c,method,frequency,repeat,scenario,unlimited)
if nargin < 6, unlimited = false; end
rng(c.seed+1000*repeat+100*scenario+round(100*frequency),'twister');
[~,p,A,B,C,D,aw] = design_controllers(c);
if unlimited, p.min = -1e6; p.max = 1e6; end
sc = c.sim.scenarios(scenario,:);
I = c.model.inertia*sc(1);
g = c.model.arm*c.model.thrustPerPWM*sc(2)/I;
tau = c.model.motorTau*sc(3);
Ac = [0 1 0;0 -c.model.damping/I g;0 0 -1/tau];
Bc = [0;0;1/tau];
M = expm([Ac Bc;zeros(1,4)]*c.Ts);
Ad = M(1:3,1:3);
Bd = M(1:3,4);
s = target_step();
x = zeros(3,1);
duration = c.reference.cycles/frequency;
cmd = [1 method frequency c.reference.amplitude duration 0 0 0];
if method == 4, cmd(7) = c.identification.amplitude; end
for k = 1:ceil((c.sensor.calibrationTime+0.2)/c.Ts)
    [accel,gyro] = sensors(x,c);
    [s,~,~] = target_step(s,accel,gyro,adc_value(c.battery.start,c),cmd,1,p,A,B,C,D,aw);
end
cmd(8) = 1;
n = round(duration/c.Ts);
rows = zeros(n,18);
truth = zeros(n,3);
for k = 1:n
    voltage = c.battery.nominal;
    if c.sim.voltageEnabled, voltage = c.battery.start+(c.battery.end-c.battery.start)*(k-1)/max(1,n-1); end
    [accel,gyro] = sensors(x,c);
    [s,~,row] = target_step(s,accel,gyro,adc_value(voltage,c),cmd,1,p,A,B,C,D,aw);
    rows(k,:) = row;
    truth(k,:) = x';
    gain = (voltage/c.battery.nominal)^c.battery.exponent;
    disturbance = c.sim.disturbancePWM*sin(2*pi*0.37*(k-1)*c.Ts);
    x = Ad*x+Bd*(gain*row(8)+disturbance);
    if row(12) < 0 || row(12) ~= 2
        rows = rows(1:k,:);
        truth = truth(1:k,:);
        break
    end
end
trial.method = "IDENTIFICATION";
if method <= 3, trial.method = c.methods(method); end
trial.frequency = frequency;
trial.repeat = repeat;
trial.scenario = scenario;
trial.unlimited = unlimited;
trial.source = "simulation";
trial.duration = duration;

trial.truth = truth;
[trial.data,trial.metrics] = trial_data(rows,c,trial);
end

function [accel,gyro] = sensors(x,c)
angle = x(1)+c.sensor.accelNoise*randn;
accel = zeros(1,3);
accel(c.sensor.accelAxis) = c.sensor.accelSign*9.807*sin(angle+c.sensor.angleOffset);
other = setdiff(1:3,c.sensor.accelAxis);
accel(other(2)) = 9.807*cos(angle+c.sensor.angleOffset);
gyro = zeros(1,3);
gyro(c.sensor.gyroAxis) = c.sensor.gyroSign*(x(2)+c.sensor.gyroBias+c.sensor.gyroNoise*randn);
end

function adc = adc_value(voltage,c)
adc = (voltage-c.battery.offset)/c.battery.dividerRatio/c.battery.adcReference*c.battery.adcCounts;
end


