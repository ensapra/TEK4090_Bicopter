function [A,B,x0] = plant_model(model,Ts)
% Sampled arm: states are angle, rate and one thrust lag per motor (PWM counts).
% Inputs are the PWM difference and a constant 1 that carries the gravity offset.
% motorTau = [] gives the two-state arm without motor lag, used by the LQR.
motors = numel(model.thrustPerPWM);
gain = model.arm*model.thrustPerPWM(:)'/(motors*model.inertia);
stiffness = model.gravity/model.inertia;
damping = model.damping/model.inertia;
a = [0 1;-stiffness -damping];
b = [0 0;sum(gain) stiffness*model.restAngle];
if ~isempty(model.motorTau)
    tau = model.motorTau(:);
    a = [a [zeros(1,motors);gain];zeros(motors,2) -diag(1./tau)];
    b = [0 0;0 b(2,2);1./tau zeros(motors,1)];
end
n = size(a,1);
d = c2d(ss(a,b,eye(n),0),Ts);
A = d.A;
B = d.B;
x0 = [model.restAngle;zeros(n-1,1)];
end
