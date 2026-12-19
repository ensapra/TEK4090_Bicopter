function [s,pwm,logrow] = target_step(s,accel,gyro,adc,command,fresh,p,A,B,C,D,aw)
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
accAngle = asin(max(-1,min(1,p.accelSign*double(accel(p.accelAxis))/9.807)))-p.angleOffset;
rawRate = p.gyroSign*double(gyro(p.gyroAxis));
if fresh ~= 0
    s.age = 0;
    s.command = double(reshape(command,1,8));
end
cmd = s.command;
valid = all(isfinite(cmd)) && cmd(1) > 0 && mod(cmd(1),1) == 0 && ((cmd(2) >= 1 && cmd(2) <= size(A,3)) || cmd(2) == 4) && mod(cmd(2),1) == 0 && cmd(3) > 0 && cmd(3) < 1/(2*dt) && cmd(4) > 0 && cmd(4) < p.angle && cmd(5) > 0 && cmd(7) >= 0 && cmd(7) <= p.excitation && (cmd(8) == 0 || cmd(8) == 1);
if cmd(8) == 0
    s.running = false;
    s.fault = 0;
    s.x(:) = 0;
    if ~s.calibrated
        if abs(rawRate) < p.stationaryRate && all(isfinite(accel)) && all(isfinite(gyro)) && abs(norm(double(accel))-9.807) < 0.8
            s.biasSum = s.biasSum+rawRate;
            s.biasCount = s.biasCount+1;
        else
            s.biasSum = 0;
            s.biasCount = 0;
        end
        if s.biasCount*dt >= p.calibrationTime, s.bias = s.biasSum/s.biasCount; s.calibrated = true; end
    end
    s.angle = accAngle;
end
rate = rawRate-s.bias;
alpha = exp(-dt/p.fusionTau);
s.angle = alpha*(s.angle+dt*rate)+(1-alpha)*accAngle;
s.rate = exp(-dt/p.rateTau)*s.rate+(1-exp(-dt/p.rateTau))*rate;
if cmd(8) == 1 && fresh ~= 0 && cmd(1) ~= s.id && s.fault == 0
    s.id = cmd(1);
    s.elapsed = 0;
    s.stageStart = 0;
    s.stageFrequency = 0;
    s.x(:) = 0;
    if ~valid, s.fault = 7; elseif ~s.calibrated, s.fault = 6; else, s.running = true; end
end
% Field 6 enables staged sweep behavior. A fresh frequency update starts a
% new local stage clock while leaving controller and plant state untouched.
if s.running && fresh ~= 0 && cmd(6) > 0 && cmd(3) ~= s.stageFrequency
    s.stageStart = s.elapsed;
    s.stageFrequency = cmd(3);
end
if s.running
    if ~valid, s.fault = 7; end
    if s.age > p.watchdog, s.fault = 1; end
    if abs(s.angle) >= p.angle, s.fault = 2; end
    if any(~isfinite(accel)) || any(~isfinite(gyro)), s.fault = 5; end
    if s.elapsed >= cmd(5), s.running = false; end
    if s.fault ~= 0, s.running = false; end
end
reference = 0;
raw = 0;
applied = 0;
sat = 0;
pwm = zeros(1,2);
if s.running
    stageElapsed = s.elapsed-s.stageStart;
    referenceTime = s.elapsed;
    if cmd(6) > 0, referenceTime = stageElapsed; end
    halfCycle = floor((referenceTime+1e-9)*2*cmd(3));
    if cmd(6) > 0
        halfCycle = min(halfCycle,max(0,round(2*cmd(3)*cmd(6))-1));
    end
    reference = cmd(4)*(1-2*mod(halfCycle,2));
    m = cmd(2);
    measurement = [reference-s.angle;-s.rate];
    if cmd(2) == 4
        k = floor((s.elapsed+1e-9)/p.holdTime);
        pattern = [1 -1 -1 1];
        raw = cmd(7)*pattern(mod(k,4)+1);
    else
        raw = C(:,:,m)*s.x+D(:,:,m)*measurement;
    end
    right = round(p.base+p.trim+raw/2);
    left = right-round(2*p.trim+raw);
    pwm = max(p.min,min(p.max,[right left]));
    applied = pwm(1)-pwm(2)-2*p.trim;
    sat = double(any(pwm <= p.min) || any(pwm >= p.max) || abs(applied-raw) > 1.01);
    tracking = 0;
    if sat ~= 0, tracking = applied-raw; end
    if cmd(2) ~= 4, s.x = A(:,:,m)*s.x+B(:,:,m)*measurement+aw(:,m)*tracking; end
    if any(~isfinite(s.x)) || ~isfinite(raw), s.fault = 5; s.running = false; pwm(:) = 0; applied = 0; end
end
status = 0;
if s.calibrated, status = 1; end
if s.running, status = 2; end
if s.fault > 0, status = -s.fault; end
logrow = [s.tick*dt s.id s.elapsed reference s.angle rate raw applied pwm voltage double(status) sat accAngle s.bias cmd(2) cmd(3) p.BuildID];
if s.running, s.elapsed = s.elapsed+dt; end
end


