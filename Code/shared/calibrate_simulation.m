function s = calibrate_simulation(c,x,s,cmd,p,A,B,C,D,aw)
% Advance the simulated target through its gyro calibration period.
voltage = c.battery.start;
if ~c.sim.voltageEnabled, voltage = c.battery.nominal; end
adc = simulated_adc_value(voltage,c);
for k = 1:ceil((c.sensor.calibrationTime+0.2)/c.Ts)
    [accel,gyro] = simulated_sensors(x,c);
    [s,~,~] = target_step(s,accel,gyro,adc,cmd,1,p,A,B,C,D,aw);
end
end
