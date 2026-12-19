function [nominal,heavy,wide] = original_parameters()
% Derive the nominal plant from the original project: CAD data file plus the
% motor and propeller block values in BiCopter_Model.slx. HEAVY is the same
% plant with published part weights instead of the CAD densities, WIDE uses
% the CAD pivot-to-motor distance for the thrust torque.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
run(fullfile(root,'Experiments','Bicopter_Virtual_Experiments','BiCopter_Model_DataFile.m'));
T = smiData.RigidTransform;
S = smiData.Solid;
pcb = frame(T(19))/frame(T(20));
nano = pcb*frame(T(21))/frame(T(22));
parts = {S(1),eye(4); ...
    S(22),frame(T(15))/frame(T(16)); ...
    S(22),frame(T(17))/frame(T(18)); ...
    S(3),pcb; ...
    S(20),frame(T(1))/frame(T(2)); ...
    S(20),frame(T(5))/frame(T(6)); ...
    S(2),frame(T(11))/frame(T(12)); ...
    S(2),frame(T(13))/frame(T(14))};
parts = [parts;nano_parts(T,S,nano)];
pivot = T(10); % Stand-to-arm joint as seen from the arm

motor.Kv = 0.072e-3*60/(2*pi); % V s/rad
motor.R = [1.9 0.7];           % DC Motor1 slows the rising side, DC Motor the other.
motor.J = 1e-9+1e-6;           % Motor plus the propeller block default, kg m^2
prop.D = 0.02;
prop.kt = 0.5;
prop.kp = 0.13;
prop.rho = 1.225;
volts = 2.5;                   % Mid-point voltage
voltsPerPWM = 5/255;           % Assumed mapping in original_sweep_block
speed = zeros(1,2);
for k = 1:2
    drag = prop.kp*prop.rho*prop.D^5/(2*pi)^3;
    back = motor.Kv^2/motor.R(k);
    speed(k) = (-back+sqrt(back^2+4*drag*motor.Kv*volts/motor.R(k)))/(2*drag);
    slowing = back+2*drag*speed(k);
    lift = prop.kt*prop.rho*prop.D^4/(2*pi)^2;
    nominal.motorTau(k) = motor.J/slowing;
    nominal.thrustPerPWM(k) = 2*lift*speed(k)*motor.Kv/motor.R(k)/slowing*voltsPerPWM;
    thrust(k) = lift*speed(k)^2; %#ok<AGROW>
end
nominal.arm = 0.02;            % PS Gain in the AeroDynamics subsystem
nominal.damping = 1e-6*180/pi; % Revolute2 damping, N m/(deg/s) to N m s/rad
[nominal.inertia,nominal.gravity,hang] = pendulum(parts,pivot);
nominal.restAngle = hang+nominal.arm*(thrust(1)-thrust(2))/nominal.gravity;

weights = [0.063 0.050 0.050 0.015 0.0051 0.0051 0.0005 0.0005]; % Arm, cells, PCB, motors, propellers
for k = 1:numel(weights), parts{k,1} = reweigh(parts{k,1},weights(k)); end
heavy = nominal;
[heavy.inertia,heavy.gravity,hang] = pendulum(parts,pivot);
heavy.restAngle = hang+heavy.arm*(thrust(1)-thrust(2))/heavy.gravity;

wide = nominal;
wide.arm = 0.09;
wide.restAngle = nominal.restAngle+(wide.arm-nominal.arm)*(thrust(1)-thrust(2))/nominal.gravity;

names = {'Nominal','Published weights','CAD arm length'};
models = {nominal,heavy,wide};
for k = 1:3
    m = models{k};
    fprintf('%s: arm %.2f m, inertia %.4g kg m^2, gravity %.4g N m/rad (%.1f 1/s^2), rest %.2f deg\n',names{k},m.arm,m.inertia,m.gravity,m.gravity/m.inertia,rad2deg(m.restAngle));
    fprintf('  %.4f rad/s^2 per PWM count\n',m.arm*mean(m.thrustPerPWM)/m.inertia);
end
fprintf('Motor lags %.3f and %.3f s, thrust %.3g and %.3g N/count, thrust at mid-point %.4f and %.4f N\n',nominal.motorTau,nominal.thrustPerPWM,thrust);
end

function parts = nano_parts(T,S,nano)
% Small parts of the Arduino assembly, placed by the names in the data file.
solids = extractBefore(string({S.ID}),'*');
solids = strip(solids,'"');
ids = extractBetween(string({T.ID}),'[',']');
parts = cell(0,2);
for k = 23:52
    path = split(ids{k},':');
    solid = solids == regexprep(path(end),'-\d+$','');
    if ~any(solid), continue; end % Sub-assembly frame
    H = frame(T(k));
    if numel(path) == 3, H = frame(T(ids == join(path(1:2),':')))*H; end
    parts(end+1,:) = {S(solid),nano*H}; %#ok<AGROW>
end
end

function H = frame(t)
% Homogeneous transform from an axis-angle data entry, millimetres.
u = t.axis(:)/max(norm(t.axis),eps);
K = [0 -u(3) u(2);u(3) 0 -u(1);-u(2) u(1) 0];
H = [eye(3)+sin(t.angle)*K+(1-cos(t.angle))*K^2 t.translation(:);0 0 0 1];
end

function [inertia,stiffness,hang] = pendulum(parts,pivot)
% Inertia about the pivot axis and the gravity torque of the moving parts.
axis = [0;0;1];
inertia = 0;
moment = zeros(3,1); % In arm axes: x along the arm, y up.
for k = 1:size(parts,1)
    s = parts{k,1};
    H = parts{k,2};
    p = H*[s.CoM(:);1];
    r = p(1:3)-pivot.translation(:);
    r = r-axis*(axis'*r);
    products = [0 s.PoI(3) s.PoI(2);s.PoI(3) 0 s.PoI(1);s.PoI(2) s.PoI(1) 0];
    own = H(1:3,1:3)*(diag(s.MoI)+products)*H(1:3,1:3)';
    inertia = inertia+(axis'*own*axis+s.mass*(r'*r))*1e-6;
    moment = moment+s.mass*r*1e-3;
end
stiffness = 9.80665*norm(moment);
hang = pivot.angle-pi/2-atan2(moment(2),moment(1)); % Centre of mass straight down
end

function s = reweigh(s,mass)
s.MoI = s.MoI*mass/s.mass;
s.PoI = s.PoI*mass/s.mass;
s.mass = mass;
end
