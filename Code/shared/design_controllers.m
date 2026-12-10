function [bank,p,A,B,C,D,aw] = design_controllers(c)
persistent cachedKey cachedBank
key = jsonencode({c.Ts,c.model,c.pid,c.lqr,c.hinf,c.antiwindup});
if ~isequal(key,cachedKey), cachedBank = {design_pid(c),design_lqr(c),design_hinf(c)}; cachedKey = key; end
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

function d = design_hinf(c)
[A,B] = design_plant(c);
E = B*c.hinf.disturbancePWM;
Q = c.hinf.Q*c.Ts;
R = c.hinf.R*c.Ts;
lo = 0;
hi = 1;
ok = false;
for j = 1:20
    ok = game_riccati(A,B,E,Q,R,hi);
    if ok, break; end
    hi = hi*2;
end
if ~ok, error('bicopter:HinfDesign','Could not find a feasible H-infinity bound. Check model and weights.'); end
for j = 1:22
    mid = (lo+hi)/2;
    if game_riccati(A,B,E,Q,R,mid), hi = mid; else, lo = mid; end
end
gamma = hi*c.hinf.gammaMargin;
[ok,K,P,L] = game_riccati(A,B,E,Q,R,gamma);
if ~ok, error('bicopter:HinfDesign','H-infinity Riccati solution failed. Check the weights and gamma margin.'); end
Acl = A-B*K;
F = Q+K'*R*K;
S = gamma^2-E'*P*E;
certificate = Acl'*P*Acl-P+F+Acl'*P*E*(S\(E'*P*Acl));
d.name = "HINF";
d.A = 1;
d.B = [c.Ts 0];
d.C = -K(3);
d.D = -K(1:2);
d.aw = c.Ts*c.antiwindup/d.C;
d.info = struct('K',K,'P',P,'gamma',gamma,'lowerBound',lo,'disturbanceGain',E,'worstCaseFeedback',L,'certificateResidual',norm(certificate,'fro'),'poles',eig(Acl));
end

function [ok,K,P,L] = game_riccati(A,B,E,Q,R,gamma)
K = zeros(1,size(A,1));
L = K;
ok = false;
G = [B E];
W = diag([R -gamma^2]);
[P,gain,poles,info] = idare(A,G,Q,W,[],[]);
if isempty(P) || info.Report ~= 0 || any(~isfinite(P),'all') || min(eig(P)) < -1e-7, return; end
H = W+G'*P*G;
if H(2,2) >= -1e-12 || H(1,1)-H(1,2)^2/H(2,2) <= 0, return; end
K = gain(1,:);
L = gain(2,:);
ok = max(abs(poles)) < 1 && max(abs(eig(A-B*K))) < 1;
end

function [A,B] = design_plant(c)
g = c.model.arm*c.model.thrustPerPWM/c.model.inertia;
a = [0 1;0 -c.model.damping/c.model.inertia];
b = [0;-g];
m = expm([a b;zeros(1,3)]*c.Ts);
A = [m(1:2,1:2) zeros(2,1);c.Ts 0 1];
B = [m(1:2,3);0];
end


function [p,A,B,C,D,aw] = pack_target(c,bank)
p = struct('Ts',c.Ts,'base',c.motor.base,'min',c.motor.min,'max',c.motor.max,'trim',c.motor.trim,'angle',c.safety.angle,'watchdog',c.safety.watchdog,'accelAxis',c.sensor.accelAxis,'gyroAxis',c.sensor.gyroAxis,'accelSign',c.sensor.accelSign,'gyroSign',c.sensor.gyroSign,'angleOffset',c.sensor.angleOffset,'fusionTau',c.sensor.fusionTau,'rateTau',c.sensor.rateTau,'calibrationTime',c.sensor.calibrationTime,'stationaryRate',c.sensor.stationaryRate,'adcReference',c.battery.adcReference,'adcCounts',c.battery.adcCounts,'dividerRatio',c.battery.dividerRatio,'voltageOffset',c.battery.offset,'holdTime',c.identification.hold,'excitation',c.identification.amplitude);
p.min = round(max(0,min(255,p.min)));
p.max = round(max(p.min,min(255,p.max)));
A = zeros(2,2,3);
B = zeros(2,2,3);
C = zeros(1,2,3);
D = zeros(1,2,3);
aw = zeros(2,3);
for j = 1:3
    n = size(bank{j}.A,1);
    A(1:n,1:n,j) = bank{j}.A;
    B(1:n,:,j) = bank{j}.B;
    C(:,1:n,j) = bank{j}.C;
    D(:,:,j) = bank{j}.D;
    aw(1:n,j) = bank{j}.aw;
end
digest = java.security.MessageDigest.getInstance('SHA-256');
digest.update(unicode2native(jsonencode({p,A,B,C,D,aw}),'UTF-8'));
bytes = typecast(digest.digest(),'uint8');
p.BuildID = double(bytes(1))*65536+double(bytes(2))*256+double(bytes(3));
end

