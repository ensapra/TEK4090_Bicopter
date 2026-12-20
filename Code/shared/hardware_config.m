function c = hardware_config(c)
% Apply the commissioning limit to the host and deployed controller.
if isfield(c.hardware,'angleLimit')
    limit = c.hardware.angleLimit;
else
    limit = min(c.safety.angle,deg2rad(15));
end
validateattributes(limit,{'numeric'},{'real','finite','scalar','positive','<',pi/2});
if c.reference.amplitude >= limit
    error('Bicopter:HardwareAngleLimit','The reference amplitude must be below the hardware angle limit.');
end
c.safety.angle = limit;
end
