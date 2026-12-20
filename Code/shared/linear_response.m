function [z,angle] = linear_response(c,d,model)
% Sampled loop: arm, motor lags, angle fusion, gyro filter and controller.
[Ap,Bp] = plant_model(model,c.Ts);
nx = size(Ap,1);
n = size(d.A,1);
al = exp(-c.Ts/c.sensor.fusionTau);
be = exp(-c.Ts/c.sensor.rateTau);
H = zeros(2,nx+2); % Estimates from plant and old estimates.
H(1,[1 2 nx+1]) = [1-al al*c.Ts al];
H(2,[2 nx+2]) = [1-be be];
y = [-H zeros(2,n)]; % Error and negative rate at zero reference.
u = [zeros(1,nx+2) d.C]+d.D*y;
A = blkdiag(Ap,zeros(2),d.A);
A(nx+1:nx+2,1:nx+2) = H;
A = A+[Bp(:,1);zeros(2+n,1)]*u+[zeros(nx+2,nx+2+n);d.B*y];
B = [Bp(:,1)*d.D(1);zeros(2,1);d.B(:,1)];
z = eig(A);
time = (0:round(120/c.Ts)-1)'*c.Ts;
angle = NaN(size(time));
if any(abs(z) >= 1)
    return;
end
gravity = [Bp(:,2);zeros(2+n,1)];
amplitude = c.reference.amplitude;
% Start at the negative target equilibrium and apply a step of twice the amplitude.
initial = (eye(size(A))-A)\(gravity-B*amplitude);
angleOutput = [1 zeros(1,size(A,1)-1)];
loop = ss(A,2*amplitude*B,angleOutput,0,c.Ts);
angle = initial(1)+step(loop,time);
end
