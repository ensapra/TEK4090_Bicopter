function [bank,p,A,B,C,D,aw] = design_controllers(c)
persistent cachedKey cachedBank
key = jsonencode({c.Ts,c.model,c.pid,c.lqr,c.antiwindup});
if ~isequal(key,cachedKey)
    cachedBank = {design_pid(c),design_lqr(c)};
    cachedKey = key;
end
bank = cachedBank;
if nargout > 1, [p,A,B,C,D,aw] = pack_target(c,bank); end
end
function d = design_pid(c)
a = exp(-c.Ts/c.pid.rateTau);
d.name = "PID";
d.A = [1 0;0 a];
d.B = [c.Ts 0;0 1-a];
d.C = [c.pid.Ki c.pid.Kd*a];
d.D = [c.pid.Kp c.pid.Kd*(1-a)];
d.aw = [0;0];
if c.pid.Ki > 0, d.aw(1) = c.Ts*c.antiwindup/c.pid.Ki; end
d.info = struct('Kp',c.pid.Kp,'Ki',c.pid.Ki,'Kd',c.pid.Kd);
end

function d = design_lqr(c)
[A,B] = design_plant(c);
[K,~,poles] = dlqr(A,B,c.lqr.Q,c.lqr.R);
d.name = "LQR";
d.A = 1;
d.B = [c.Ts 0];
d.C = -K(3);
d.D = -K(1:2);
d.aw = c.Ts*c.antiwindup/d.C;
d.info = struct('K',K,'poles',poles);
end

function [A,B] = design_plant(c)
% LQR design states: angle error, negative rate, integral error.
model = c.model;
model.motorTau = [];
[a,b] = plant_model(model,c.Ts);
A = [a zeros(2,1);c.Ts 0 1];
B = [-b(:,1);0];
end


function [p,A,B,C,D,aw] = pack_target(c,bank)
sensor = c.sensor;
battery = c.battery;
p = struct('Ts',c.Ts,'base',c.motor.base,'min',c.motor.min,'max',c.motor.max, ...
    'trim',c.motor.trim,'angle',c.safety.angle,'watchdog',c.safety.watchdog, ...
    'accelAxis',sensor.accelAxis,'gyroAxis',sensor.gyroAxis, ...
    'accelSign',sensor.accelSign,'gyroSign',sensor.gyroSign,'angleOffset',sensor.angleOffset, ...
    'fusionTau',sensor.fusionTau,'rateTau',sensor.rateTau, ...
    'calibrationTime',sensor.calibrationTime,'stationaryRate',sensor.stationaryRate, ...
    'adcReference',battery.adcReference,'adcCounts',battery.adcCounts, ...
    'dividerRatio',battery.dividerRatio,'voltageOffset',battery.offset, ...
    'holdTime',c.identification.hold,'excitation',c.identification.amplitude);
% Only hardware_config sets this. It turns on the zeroing before every run.
if isfield(sensor,'zeroing'), p.zeroing = sensor.zeroing; end
p.min = round(max(0,min(255,p.min)));
p.max = round(max(p.min,min(255,p.max)));
nControllers = numel(bank);
A = zeros(2,2,nControllers);
B = zeros(2,2,nControllers);
C = zeros(1,2,nControllers);
D = zeros(1,2,nControllers);
aw = zeros(2,nControllers);
for j = 1:nControllers
    n = size(bank{j}.A,1);
    A(1:n,1:n,j) = bank{j}.A;
    B(1:n,:,j) = bank{j}.B;
    C(:,1:n,j) = bank{j}.C;
    D(:,:,j) = bank{j}.D;
    aw(1:n,j) = bank{j}.aw;
end
% 24 bits fit exactly in the telemetry value.
bytes = unicode2native(jsonencode({p,A,B,C,D,aw}),'UTF-8');
signature = uint32(2166136261);
for k = 1:numel(bytes)
    signature = bitxor(signature,uint32(bytes(k)));
    signature = uint32(mod(uint64(signature)*uint64(16777619),uint64(2^32)));
end
p.BuildID = double(bitand(signature,uint32(16777215)));
end

