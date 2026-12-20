function c = bicopter_config()
% Settings used by all numerical examples in the paper.
c.Ts = 0.01;
c.seed = 4090;
c.methods = ["PID","LQR"];
c.model = reference_plant("nominal");
c.reference.amplitude = deg2rad(25);
c.reference.sweepFrequencies = round(0.025*1.25.^(0:15),3,'significant');
c.reference.cycles = 3;
c.reference.warmupCycles = 1;
c.criteria.tolerance = deg2rad(2.5);
c.criteria.dwell = 0.2;
c.criteria.requiredTransitionFraction = 0.9;
c.criteria.maxMissedFraction = 0.01;
c.pid = struct('Kp',180,'Ki',70,'Kd',10,'rateTau',0.04);
c.lqr = struct('Q',diag([1100 30 45]),'R',0.01);
c.antiwindup = 4;
c.motor = struct('base',80,'min',0,'max',160,'trim',0);
c.safety.angle = deg2rad(40);
c.sensor = struct('fusionTau',0.5,'rateTau',0.025,'calibrationTime',2, ...
    'stationaryRate',deg2rad(2),'accelNoise',deg2rad(0.8), ...
    'gyroNoise',deg2rad(0.3),'gyroBias',deg2rad(0.7));
c.voltage = 7.4;
c.sim.plants = [];
c.sim.disturbancePWM = 0.5;
c.output = fullfile(fileparts(fileparts(mfilename('fullpath'))),'results');
end
