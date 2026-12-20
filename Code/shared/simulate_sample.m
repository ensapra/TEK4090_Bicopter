function [s,x,row,reason] = simulate_sample(c,s,x,cmd,controller,plant,voltage,disturbance,started)
% Read the simulated sensors, run the controller, and advance the plant.
[accel,gyro] = simulated_sensors(x,c);
adc = simulated_adc_value(voltage,c);
[s,~,row] = target_step(s,accel,gyro,adc,cmd,1,controller{:});
gain = (voltage/c.battery.nominal)^c.battery.exponent;
x = plant.A*x+plant.B*[gain*row(8)+disturbance;1];
[row(12),reason] = stop_status(row(12),x(1),started,c);
end

function [status,reason] = stop_status(status,angle,started,c)
% The angle stop uses the estimated angle, as on the board.
reason = "";
if status == -2
    reason = sprintf("estimated arm angle reached the +/-%.1f deg limit (c.safety.angle), true angle %.1f deg",rad2deg(c.safety.angle),rad2deg(angle));
elseif status < 0
    reason = sprintf("controller fault %g",status);
elseif status == 2 && ~isfinite(angle)
    status = -2;
    reason = "true arm angle is not finite";
elseif status == 2 && toc(started) > c.sim.timeout
    status = -8;
    reason = sprintf("wall-clock limit of %g s exceeded",c.sim.timeout);
end
end
