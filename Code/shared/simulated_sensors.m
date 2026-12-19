function [accel,gyro] = simulated_sensors(x,c)
angle = x(1)+c.sensor.accelNoise*randn;
accel = zeros(1,3);
accel(c.sensor.accelAxis) = c.sensor.accelSign*9.807*sin(angle+c.sensor.angleOffset);
other = setdiff(1:3,c.sensor.accelAxis);
accel(other(2)) = 9.807*cos(angle+c.sensor.angleOffset);
gyro = zeros(1,3);
gyro(c.sensor.gyroAxis) = c.sensor.gyroSign*(x(2)+c.sensor.gyroBias+c.sensor.gyroNoise*randn);
end
