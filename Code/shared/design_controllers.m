function bank = design_controllers(c)
persistent cachedKey cachedBank
key = jsonencode({c.Ts,c.model,c.pid,c.lqr,c.antiwindup});
if ~isequal(key,cachedKey)
    cachedBank = {design_pid(c),design_lqr(c)};
    cachedKey = key;
end
bank = cachedBank;

end
function d = design_pid(c)
a = exp(-c.Ts/c.pid.rateTau);
d.name = "PID";
d.A = [1 0;0 a];
d.B = [c.Ts 0;0 1-a];
d.C = [c.pid.Ki c.pid.Kd*a];
d.D = [c.pid.Kp c.pid.Kd*(1-a)];
d.aw = [0;0];
if c.pid.Ki > 0
    d.aw(1) = c.Ts*c.antiwindup/c.pid.Ki;
end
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
