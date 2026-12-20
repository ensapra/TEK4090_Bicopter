function [s,pwm,logrow] = target_step(s,accel,gyro,adc,command,fresh,p,A,B,C,D,aw)
% One controller sample, used on the board and in simulation.
if nargin == 0
    s.x = zeros(2,1);
    s.angle = 0;
    s.rate = 0;
    s.bias = 0;
    s.biasSum = 0;
    s.biasCount = 0;
    s.calibrated = false;
    s.id = 0;
    s.tick = 0;
    s.age = 1e6;
    s.elapsed = 0;
    s.running = false;
    s.fault = 0;
    s.command = zeros(1,8);
    s.stageStart = 0;
    s.stageFrequency = 0;
    pwm = zeros(1,2);
    logrow = zeros(1,18);
    return
end

dt = p.Ts;
s.tick = s.tick+1;
s.age = s.age+dt;
voltage = double(adc)*p.adcReference/p.adcCounts*p.dividerRatio+p.voltageOffset;
tilt = p.accelSign*double(accel(p.accelAxis))/9.807;
accAngle = asin(max(-1,min(1,tilt)))-p.angleOffset;
rawRate = p.gyroSign*double(gyro(p.gyroAxis));
if fresh ~= 0
    s.age = 0;
    s.command = double(reshape(command,1,8));
end
cmd = s.command;
runId = cmd(1);
mode = cmd(2);
frequency = cmd(3);
amplitude = cmd(4);
runDuration = cmd(5);
stageDuration = cmd(6);
excitation = cmd(7);
armed = cmd(8);
identifying = mode == 4;
valid = all(isfinite(cmd)) && runId > 0 && mod(runId,1) == 0 ...
    && ((mode >= 1 && mode <= size(A,3)) || identifying) && mod(mode,1) == 0 ...
    && frequency > 0 && frequency < 1/(2*dt) && amplitude > 0 && amplitude < p.angle ...
    && runDuration > 0 && excitation >= 0 && excitation <= p.excitation ...
    && (armed == 0 || armed == 1);

sensorOK = all(isfinite(accel)) && all(isfinite(gyro));
if armed == 0
    s.running = false;
    s.fault = 0;
    s.x(:) = 0;
    if ~s.calibrated
        if abs(rawRate) < p.stationaryRate && sensorOK && abs(norm(double(accel))-9.807) < 0.8
            s.biasSum = s.biasSum+rawRate;
            s.biasCount = s.biasCount+1;
        else
            s.biasSum = 0;
            s.biasCount = 0;
        end
        if s.biasCount*dt >= p.calibrationTime
            s.bias = s.biasSum/s.biasCount;
            s.calibrated = true;
        end
    end
    s.angle = accAngle;
end
rate = rawRate-s.bias;
alpha = exp(-dt/p.fusionTau);
s.angle = alpha*(s.angle+dt*rate)+(1-alpha)*accAngle;
rateWeight = exp(-dt/p.rateTau);
s.rate = rateWeight*s.rate+(1-rateWeight)*rate;

if armed == 1 && fresh ~= 0 && runId ~= s.id && s.fault == 0
    s.id = runId;
    s.elapsed = 0;
    s.stageStart = 0;
    s.stageFrequency = 0;
    s.x(:) = 0;
    if ~valid
        s.fault = 7;
    elseif ~s.calibrated
        s.fault = 6;
    else
        s.running = true;
    end
end
% Change the reference clock at each new frequency.
staged = stageDuration > 0;
if s.running && fresh ~= 0 && staged && frequency ~= s.stageFrequency
    s.stageStart = s.elapsed;
    s.stageFrequency = frequency;
end
if s.running
    if ~valid, s.fault = 7; end
    if s.age > p.watchdog, s.fault = 1; end
    if abs(s.angle) >= p.angle, s.fault = 2; end
    if ~sensorOK, s.fault = 5; end
    if s.elapsed >= runDuration || s.fault ~= 0, s.running = false; end
end

reference = 0;
raw = 0;
applied = 0;
sat = 0;
pwm = zeros(1,2);
if s.running
    referenceTime = s.elapsed;
    if staged, referenceTime = s.elapsed-s.stageStart; end
    halfCycle = floor((referenceTime+1e-9)*2*frequency);
    if staged
        halfCycle = min(halfCycle,max(0,round(2*frequency*stageDuration)-1));
    end
    reference = amplitude*(1-2*mod(halfCycle,2));
    measurement = [reference-s.angle;-s.rate];
    if identifying
        k = floor((s.elapsed+1e-9)/p.holdTime);
        pattern = [1 -1 -1 1];
        raw = excitation*pattern(mod(k,4)+1);
    else
        raw = C(:,:,mode)*s.x+D(:,:,mode)*measurement;
    end
    right = round(p.base+p.trim+raw/2);
    left = right-round(2*p.trim+raw);
    pwm = max(p.min,min(p.max,[right left]));
    applied = pwm(1)-pwm(2)-2*p.trim;
    sat = double(any(pwm <= p.min) || any(pwm >= p.max) || abs(applied-raw) > 1.01);
    tracking = 0;
    if sat ~= 0, tracking = applied-raw; end
    if ~identifying
        s.x = A(:,:,mode)*s.x+B(:,:,mode)*measurement+aw(:,mode)*tracking;
    end
    if any(~isfinite(s.x)) || ~isfinite(raw)
        s.fault = 5;
        s.running = false;
        pwm(:) = 0;
        applied = 0;
    end
end

status = 0;
if s.calibrated, status = 1; end
if s.running, status = 2; end
if s.fault > 0, status = -s.fault; end
logrow = [s.tick*dt s.id s.elapsed reference s.angle rate raw applied pwm voltage ...
    double(status) sat accAngle s.bias mode frequency p.BuildID];
if s.running, s.elapsed = s.elapsed+dt; end
end


