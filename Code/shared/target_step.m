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
    s.zero = 0;
    s.zeroSum = 0;
    s.halfSum = 0;
    s.zeroId = 0;
    s.stop = 0;
    s.phase = 0;
    s.clock = 0;
    s.lift = 0;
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
zeroing = isfield(p,'zeroing'); % Hardware finds its zero at the start of every run.
s.tick = s.tick+1;
s.age = s.age+dt;
voltage = double(adc)*p.adcReference/p.adcCounts*p.dividerRatio+p.voltageOffset;
tilt = p.accelSign*double(accel(p.accelAxis))/9.807;
rawAngle = asin(max(-1,min(1,tilt)))-p.angleOffset;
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
still = abs(rawRate) < p.stationaryRate && sensorOK && abs(norm(double(accel))-9.807) < 0.8;
if armed == 0
    s.running = false;
    s.phase = 0;
    s.fault = 0;
    s.x(:) = 0;
    moved = false;
    if zeroing && p.zeroing.horizontal && s.calibrated
        moved = abs(rawAngle-s.zero) > p.zeroing.levelBand || abs(rawAngle) > p.zeroing.horizontalLimit;
    end
    if zeroing && (runId ~= s.zeroId || s.id ~= 0 || ~still || moved)
        % A new run, a finished run or any movement discards the old zero.
        s.zeroId = runId;
        s.id = 0;
        s.calibrated = false;
        s.zero = 0;
        s.bias = 0;
        s.biasCount = 0;
        if ~sensorOK, s.fault = 5; end
    end
end
if armed == 0 || (s.running && s.phase == 4)
    if ~s.calibrated
        if ~still, s.biasCount = 0; end
        if s.biasCount == 0
            s.biasSum = 0;
            s.zeroSum = 0;
        end
        if still
            s.biasSum = s.biasSum+rawRate;
            s.zeroSum = s.zeroSum+rawAngle;
            s.biasCount = s.biasCount+1;
        end
        half = round(p.calibrationTime/dt/2);
        if s.biasCount == half, s.halfSum = s.zeroSum; end
        if s.biasCount*dt >= p.calibrationTime
            s.bias = s.biasSum/s.biasCount;
            s.calibrated = true;
            if zeroing
                z = p.zeroing;
                restAngle = s.zeroSum/s.biasCount;
                drift = (s.zeroSum-s.halfSum)/(s.biasCount-half)-s.halfSum/half;
                if abs(drift) > 0.5*pi/180
                    % Too slow for the gyro check, but the arm is moving.
                    s.calibrated = false;
                    s.zero = 0;
                    s.bias = 0;
                    s.biasCount = 0;
                elseif armed == 0 && z.horizontal
                    % With the arm resting level, its mean reading is the IMU offset.
                    s.stop = 0;
                    s.zero = restAngle;
                    if abs(restAngle) > z.horizontalLimit || abs(rawAngle) > z.horizontalLimit
                        s.calibrated = false;
                        s.biasCount = 0;
                        s.fault = 3;
                    end
                elseif armed == 0
                    % First stop. Use the CAD angle until both stops are measured.
                    s.stop = restAngle;
                    s.zero = restAngle-sign(restAngle)*z.stopAngle;
                    if abs(s.zero) > z.stopTolerance+z.zeroLimit
                        s.calibrated = false;
                        s.fault = 3;
                    end
                else
                    % Second stop. Level is halfway between the two.
                    s.zero = (s.stop+restAngle)/2;
                    s.stop = abs(restAngle-s.stop)/2;
                    s.lift = restAngle-s.zero;
                    s.phase = 5;
                    s.clock = 0;
                    s.biasCount = 0;
                    if abs(s.stop-z.stopAngle) > z.stopTolerance || abs(s.zero) > z.zeroLimit, s.fault = 3; end
                end
                s.angle = restAngle-s.zero;
                s.rate = 0;
            end
        end
    end
    if ~zeroing || (armed == 0 && ~s.calibrated), s.angle = rawAngle-s.zero; end
end
accAngle = rawAngle-s.zero;
rate = rawRate-s.bias;
alpha = exp(-dt/p.fusionTau);
% Lecture 4, p. 57: propagation followed by measurement-error correction.
predictedAngle = s.angle+dt*rate;
innovation = accAngle-predictedAngle;
s.angle = predictedAngle+(1-alpha)*innovation;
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
    elseif ~s.calibrated || (zeroing && s.zeroId ~= runId)
        s.fault = 6;
    elseif zeroing && p.zeroing.horizontal && (~still || ...
            abs(rawAngle) > p.zeroing.horizontalLimit || abs(rawAngle-s.zero) > p.zeroing.levelBand)
        % Check the arm again on the actual arming sample.
        s.fault = 6;
    else
        s.running = true;
        s.phase = 2;
        if zeroing && ~p.zeroing.horizontal, s.phase = 3; end
        s.clock = 0;
    end
end
if s.running
    if ~valid, s.fault = 7; end
    if s.age > p.watchdog, s.fault = 1; end
    if s.phase == 2 && abs(s.angle) >= p.angle, s.fault = 2; end
    if ~sensorOK, s.fault = 5; end
    if s.elapsed >= runDuration || s.fault ~= 0, s.running = false; end
end

reference = 0;
raw = 0;
applied = 0;
sat = 0;
pwm = zeros(1,2);
if zeroing
    % Phase 3 tips the arm, 4 waits for it to rest, 5 lifts it and 2 is the run.
    z = p.zeroing;
    if s.running && s.phase ~= 2
        s.clock = s.clock+dt;
        if s.phase == 3
            if -sign(s.stop)*s.angle > z.cutAngle
                s.phase = 4;
                s.clock = 0;
                s.calibrated = false;
                s.biasCount = 0;
            else
                motor = 1;
                if s.stop > 0, motor = 2; end
                pwm(motor) = round(min(p.max,z.rampRate*s.clock));
            end
        elseif s.phase == 5
            s.lift = s.lift-sign(s.lift)*min(abs(s.lift),z.liftRate*dt);
            s.biasCount = s.biasCount+1; % Counts level samples here.
            if s.lift ~= 0 || abs(s.angle) > z.levelBand, s.biasCount = 0; end
            % The integrator carries over, so the arm stays level.
            if s.biasCount*dt >= p.calibrationTime, s.phase = 2; end
        end
        if s.phase ~= 2 && s.clock > z.timeout
            s.fault = 6+s.phase; % 9, 10 or 11.
            s.running = false;
            pwm(:) = 0;
        end
    end
end
% Change the reference clock at each new frequency.
staged = stageDuration > 0;
if s.running && s.phase == 2 && staged && frequency ~= s.stageFrequency
    s.stageStart = s.elapsed;
    s.stageFrequency = frequency;
end
if s.running && (s.phase == 2 || s.phase == 5)
    openLoop = identifying && s.phase == 2;
    j = mode;
    if identifying, j = 1; end % PID lifts the arm for identification.
    referenceTime = s.elapsed;
    if staged, referenceTime = s.elapsed-s.stageStart; end
    halfCycle = floor((referenceTime+1e-9)*2*frequency);
    if staged
        halfCycle = min(halfCycle,max(0,round(2*frequency*stageDuration)-1));
    end
    reference = amplitude*(1-2*mod(halfCycle,2));
    if s.phase == 5, reference = s.lift; end
    measurement = [reference-s.angle;-s.rate];
    if openLoop
        k = floor((s.elapsed+1e-9)/p.holdTime);
        pattern = [1 -1 -1 1];
        raw = excitation*pattern(mod(k,4)+1);
    else
        raw = C(:,:,j)*s.x+D(:,:,j)*measurement;
    end
    right = round(p.base+p.trim+raw/2);
    left = right-round(2*p.trim+raw);
    pwm = max(p.min,min(p.max,[right left]));
    applied = pwm(1)-pwm(2)-2*p.trim;
    sat = double(any(pwm <= p.min) || any(pwm >= p.max) || abs(applied-raw) > 1.01);
    tracking = 0;
    if sat ~= 0, tracking = applied-raw; end
    if ~openLoop
        s.x = A(:,:,j)*s.x+B(:,:,j)*measurement+aw(:,j)*tracking;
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
if s.running, status = s.phase; end
if s.fault > 0, status = -s.fault; end
loggedId = s.id;
if zeroing
    % Show which run the status belongs to. Before it starts, the reference and
    % frequency columns hold the zero and the stop angle.
    loggedId = runId;
    if s.phase ~= 2
        reference = s.zero;
        frequency = s.stop;
    end
end
logrow = [s.tick*dt loggedId s.elapsed reference s.angle rate raw applied pwm voltage ...
    double(status) sat accAngle s.bias mode frequency p.BuildID];
if s.running && s.phase == 2, s.elapsed = s.elapsed+dt; end
end


