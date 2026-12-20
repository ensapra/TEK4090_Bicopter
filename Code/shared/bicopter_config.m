function c = bicopter_config()
c = bicopter_defaults();
% Reference: +/- angle, full cycles per second.
c.reference.amplitude = deg2rad(25);
c.reference.frequencies = 0.1;
% Simulation and hardware use the same sweep. Each stage is 25% faster, up to 0.8 Hz.
c.reference.sweepFrequencies = round(0.025*1.25.^(0:15),3,'significant');
c.reference.cycles = 3;
c.reference.repeats = 1;

% Controller tuning. Q weights angle, rate and integral error.
c.pid.Kp = 180;
c.pid.Ki = 70;
c.pid.Kd = 10;
c.lqr.Q = diag([1100 30 45]);
c.lqr.R = 0.01;

% Hardware.
c.hardware.ip = '192.168.86.46';
c.motor.base = 80;
c.motor.max = 160;
c.safety.angle = deg2rad(40); % Stops a run, in simulation and on hardware.
end

function c = bicopter_defaults()
% Default rig and sensor values.
c.Ts = 0.01;
c.criteria.tolerance = deg2rad(2.5); % 5% of the 50 deg switch.
c.criteria.dwell = 0.2;


c.original.motorFullScale = 5; % Full-scale voltage assumed for the reference model.
c.model = reference_plant("virtual",c.original.motorFullScale);
c.motor.min = 0;
c.motor.trim = 0;
c.safety.watchdog = 0.75;
c.sensor.accelAxis = 1;
c.sensor.gyroAxis = 2;
c.sensor.accelSign = 1;
c.sensor.gyroSign = -1; % Positive X tilt corresponds to negative Y rate on this rig.
c.sensor.angleOffset = 0;
c.battery.dividerRatio = 3;
c.battery.offset = 0;

c.seed = 4090;
c.methods = ["PID","LQR"];
c.reference.warmupCycles = 1;
c.criteria.requiredTransitionFraction = 0.9;
c.criteria.maxSaturationFraction = 0.25; % Kept for matching older result settings.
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
c.sim.method = 1;
c.sim.frequency = 0.1;
c.sim.disturbancePWM = 0.5;
c.hardware.port = 25000;
c.hardware.heartbeat = 0.1;
c.hardware.timeout = 3;
c.hardware.connectTimeout = 10;
c.hardware.zeroTimeout = 30; % Seconds to wait for the arm to lie still before the motors start.
% Start of every hardware run: tip the arm to its other stop, then lift it level.
c.hardware.zeroing.horizontal = true; % false selects the two-stop procedure.
c.hardware.zeroing.horizontalLimit = deg2rad(5); % Maximum offset at level.
c.hardware.zeroing.stopAngle = deg2rad(47); % Stop on either side, from the CAD.
c.hardware.zeroing.stopTolerance = deg2rad(8);
c.hardware.zeroing.zeroLimit = deg2rad(15); % Largest accepted zero correction.
c.hardware.zeroing.rampRate = 20; % PWM counts per second, up to c.motor.max.
c.hardware.zeroing.cutAngle = deg2rad(10); % Motor off this far past the middle.
c.hardware.zeroing.liftRate = deg2rad(15); % Reference speed while lifting, per second.
c.hardware.zeroing.levelBand = deg2rad(2); % Hold this for calibrationTime to start.
c.hardware.zeroing.timeout = 15; % Seconds allowed for each phase.
c.hardware.model = 'Bicopter_Project_Hardware';
c.identification.duration = 30;
c.identification.amplitude = 10;
c.identification.hold = 0.4;
c.output = fullfile(fileparts(fileparts(mfilename('fullpath'))),'results');

end
