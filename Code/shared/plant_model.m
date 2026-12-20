function [A,B,x0] = plant_model(model,Ts)
% States: angle, rate and optional motor lag. Inputs: PWM difference and gravity offset.
% Set motorTau = [] for the LQR design model.
gain = model.angularGain(:)'/numel(model.angularGain);
stiffness = model.stiffness;
damping = model.dampingRate;
a = [0 1;-stiffness -damping];
b = [0 0;sum(gain) stiffness*model.restAngle];
if ~isempty(model.motorTau)
    tau = model.motorTau(:);
    motors = numel(tau);
    a = [a [zeros(1,motors);gain];zeros(motors,2) -diag(1./tau)];
    b = [0 0;0 b(2,2);1./tau zeros(motors,1)];
end
n = size(a,1);
d = c2d(ss(a,b,eye(n),0),Ts);
A = d.A;
B = d.B;
x0 = [model.restAngle;zeros(n-1,1)];
end
