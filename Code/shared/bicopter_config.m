function c = bicopter_config()
c = bicopter_defaults();
% Reference: +/- angle, full cycles per second.
c.reference.amplitude = deg2rad(10);
c.reference.frequencies = 0.1;
c.reference.sweepFrequencies = 0.01:0.005:0.80;
c.reference.cycles = 5;
c.reference.repeats = 1;

% Controller tuning. Q weights angle, rate and integral error.
c.pid.Kp = 60;
c.pid.Ki = 50;
c.pid.Kd = 75;
c.lqr.Q = diag([300 15 100]);
c.lqr.R = 0.01;

% Hardware.
c.hardware.ip = '192.168.0.28';
c.motor.base = 80;
c.motor.max = 160;
c.safety.angle = deg2rad(180); % Simulation limit.
c.hardware.angleLimit = deg2rad(15); % Commissioning limit for the estimated angle.
end
