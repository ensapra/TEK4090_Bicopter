function trials = simulate_sweep(c,method,repeat)
% Ascending frequency sweep with plant, estimator and controller state carried.
freqs = c.reference.sweepFrequencies;
rng(c.seed+1000*repeat+100+round(100*freqs(1)),'twister');
bank = design_controllers(c);
controller = bank{method};
model = c.model;
if ~isempty(c.sim.plants)
    model = c.sim.plants;
end
[Ad,Bd,x] = plant_model(model,c.Ts);
s = calibrate(c,x);
state = zeros(size(controller.A,1),1);
samples = ceil(c.reference.cycles./freqs/c.Ts-1e-10);
elapsed = 0;
trials = cell(1,numel(freqs));
for stage = 1:numel(freqs)
    stageStart = elapsed;
    frequency = freqs(stage);
    duration = c.reference.cycles/frequency;
    rows = zeros(samples(stage),11);
    truth = zeros(samples(stage),numel(x));
    for sample = 1:samples(stage)
        truth(sample,:) = x';
        [angle,rate] = sensors(x,c);
        [s,gyro] = estimate(s,angle,rate,c);
        status = 2;
        reference = 0;
        raw = 0;
        applied = 0;
        pwm = [0 0];
        clipped = 0;
        if abs(s.angle) >= c.safety.angle
            status = -2;
        else
            halfCycle = floor((elapsed-stageStart+1e-9)*2*frequency);
            halfCycle = min(halfCycle,2*c.reference.cycles-1);
            reference = c.reference.amplitude*(1-2*mod(halfCycle,2));
            measurement = [reference-s.angle;-s.rate];
            raw = controller.C*state+controller.D*measurement;
            right = round(c.motor.base+c.motor.trim+raw/2);
            left = right-round(2*c.motor.trim+raw);
            pwm = max(c.motor.min,min(c.motor.max,[right left]));
            applied = pwm(1)-pwm(2)-2*c.motor.trim;
            clipped = double(any(pwm <= c.motor.min) || any(pwm >= c.motor.max) || abs(applied-raw) > 1.01);
            tracking = 0;
            if clipped
                tracking = applied-raw;
            end
            state = controller.A*state+controller.B*measurement+controller.aw*tracking;
        end
        disturbance = c.sim.disturbancePWM*sin(2*pi*0.37*elapsed);
        x = Ad*x+Bd*[applied+disturbance;1];
        assert(all(isfinite([x;state;raw])),'Bicopter:Nonfinite','Simulation became nonfinite.');
        s.tick = s.tick+1;
        rows(sample,:) = [s.tick*c.Ts (sample-1)*c.Ts reference s.angle gyro raw applied pwm status clipped];
        elapsed = elapsed+c.Ts;
        if status < 0
            rows = rows(1:sample,:);
            truth = truth(1:sample,:);
            break
        end
    end
    trial = struct('method',c.methods(method),'frequency',frequency,'repeat',repeat, ...
        'duration',duration,'sweepStart',stageStart,'stage',stage,'truth',truth);
    [trial.data,trial.metrics] = trial_data(rows,c,trial);
    trials{stage} = trial;
    if ~trial.metrics.reliable
        trials = trials(1:stage);
        break
    end
end
end

function s = calibrate(c,x)
% Retain the paper's stationary bias calibration and noise-stream ordering.
s = struct('angle',0,'rate',0,'bias',0,'tick',0);
count = 0;
total = 0;
calibrated = false;
for k = 1:ceil((c.sensor.calibrationTime+0.2)/c.Ts)
    [angle,rate] = sensors(x,c);
    if ~calibrated
        if abs(rate) >= c.sensor.stationaryRate
            count = 0;
        end
        if count == 0
            total = 0;
        end
        if abs(rate) < c.sensor.stationaryRate
            total = total+rate;
            count = count+1;
        end
        if count*c.Ts >= c.sensor.calibrationTime
            s.bias = total/count;
            calibrated = true;
        end
    end
    s.angle = angle;
    [s,~] = estimate(s,angle,rate,c);
    s.tick = s.tick+1;
end
assert(calibrated,'Bicopter:Calibration','Simulated gyro calibration did not finish.');
end

function [angle,rate] = sensors(x,c)
noisyAngle = x(1)+c.sensor.accelNoise*randn;
angle = asin(max(-1,min(1,9.807*sin(noisyAngle)/9.807)));
rate = x(2)+c.sensor.gyroBias+c.sensor.gyroNoise*randn;
end

function [s,gyro] = estimate(s,angle,rate,c)
gyro = rate-s.bias;
alpha = exp(-c.Ts/c.sensor.fusionTau);
predicted = s.angle+c.Ts*gyro;
s.angle = predicted+(1-alpha)*(angle-predicted);
weight = exp(-c.Ts/c.sensor.rateTau);
s.rate = weight*s.rate+(1-weight)*gyro;
end
