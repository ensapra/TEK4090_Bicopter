function [status,reason] = simulation_stop(status,angle,started,limit,c)
% Stop on the true angle or timeout. The estimated angle folds at +/-90 degrees.
reason = "";
if status == -2
    reason = sprintf("estimated arm angle reached the +/-%.1f deg limit (c.safety.angle), true angle %.1f deg",rad2deg(c.safety.angle),rad2deg(angle));
elseif status < 0
    reason = sprintf("controller fault %g",status);
elseif status == 2 && (~isfinite(angle) || abs(angle) >= c.safety.angle)
    status = -2;
    reason = sprintf("true arm angle %.1f deg reached the +/-%.1f deg limit (c.safety.angle)",rad2deg(angle),rad2deg(c.safety.angle));
elseif status == 2 && toc(started) > limit
    status = -8;
    reason = sprintf("wall-clock limit of %g s exceeded",limit);
end
end
