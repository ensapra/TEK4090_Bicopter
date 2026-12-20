function c = hardware_config(c)
% Check the angle limit and turn on the zeroing before every run, for the host
% and the deployed controller. All other settings are shared with simulation.
validateattributes(c.safety.angle,{'numeric'},{'real','finite','scalar','positive','<',pi/2});
if c.reference.amplitude >= c.safety.angle
    error('Bicopter:HardwareAngleLimit','The reference amplitude must be below the angle limit.');
end
c.sensor.zeroing = c.hardware.zeroing;
end
