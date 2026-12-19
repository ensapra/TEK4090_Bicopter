function c = bicopter_defaults()
% Fixed rig, sensor and implementation values. Change only when the setup changes.
c.Ts = 0.01;
c.criteria.tolerance = deg2rad(1);
c.criteria.dwell = 0.2;


% Linear version of the original Simscape model, from original_parameters().
% Sources and ranges are listed in README.md.
c.model.inertia = 1.03e-4; % kg m^2 about the pivot
c.model.arm = 0.02; % m, thrust torque arm used by the original model
c.model.thrustPerPWM = [4.73e-4 4.98e-4]; % N per PWM count of each motor
c.model.damping = 5.73e-5; % N m s/rad
c.model.motorTau = [3.80 1.45]; % s, one lag per motor
c.model.gravity = 3.64e-3; % N m/rad
c.model.restAngle = deg2rad(4.47); % Balance angle at base PWM
c.motor.min = 0;
c.motor.trim = 0;
c.safety.watchdog = 0.75;
c.sensor.accelAxis = 1;
c.sensor.gyroAxis = 2;
c.sensor.accelSign = 1;
c.sensor.gyroSign = 1;
c.sensor.angleOffset = 0;
c.battery.dividerRatio = 3;
c.battery.offset = 0;

c.seed = 4090;
c.methods = ["PID","LQR"];
c.model.identified = false;
c.model.source = "Estimated from the original CAD and Simscape model; not identified on our rig";
c.reference.warmupCycles = 1;
c.criteria.requiredTransitionFraction = 0.9;
c.criteria.maxSaturationFraction = 0.25;
c.criteria.maxVoltageSpread = 0.3;
c.criteria.maxMissedFraction = 0.01;
c.criteria.maxTimingError = 0.05;
c.sensor.fusionTau = 0.5;
c.sensor.rateTau = 0.025;
c.sensor.calibrationTime = 2;
c.sensor.stationaryRate = deg2rad(2);
c.sensor.accelNoise = deg2rad(0.8);
c.sensor.gyroNoise = deg2rad(0.3);
c.sensor.gyroBias = deg2rad(0.7);
c.battery.nominal = 7.4;
c.battery.start = 8.1;
c.battery.end = 7.9;
c.battery.exponent = 2;
c.battery.pin = '0';
c.battery.adcReference = 3.3;
c.battery.adcCounts = 1023;
c.battery.socVoltage = [6.6 7.0 7.2 7.4 7.6 7.8 8.0 8.2 8.4];
c.battery.socFraction = [0 0.05 0.12 0.25 0.45 0.65 0.8 0.92 1];
c.pid.rateTau = 0.04;
c.antiwindup = 4;
c.sim.plants = []; % Optional models to simulate instead of c.model.
c.sim.voltageEnabled = false;
c.sim.timeout = 120; % Wall-clock seconds per plain MATLAB sweep.
c.sim.originalTimeout = 3600; % Wall-clock seconds per original-model run.
c.sim.method = 1;
c.sim.frequency = 0.1;
c.sim.disturbancePWM = 0.5;
c.hardware.port = 25000;
c.hardware.heartbeat = 0.1;
c.hardware.timeout = 3;
c.hardware.connectTimeout = 10;
c.hardware.model = 'Bicopter_Project_Hardware';
c.identification.duration = 30;
c.identification.amplitude = 10;
c.identification.hold = 0.4;
c.output = fullfile(fileparts(fileparts(mfilename('fullpath'))),'results');

end
