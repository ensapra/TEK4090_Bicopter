function u = finish_original_stage(u,status,reason)
% Store the active original-model stage. Negative status marks it as failed.
if status < 0, u.rows(end,12) = status; end
f = u.freq(u.j);
tr = struct('method',string(u.c.methods(u.method)),'frequency',f,'repeat',1,'scenario',1,'unlimited',false,'source','simulation','duration',u.n(u.j)*u.c.Ts,'sweepStart',u.stageStart,'stage',u.j,'stopReason',string(reason),'truth',u.truth);
[tr.data,tr.metrics] = trial_data(u.rows,u.c,tr);
u.stages{end+1} = tr;
last = u.rows(end,12);
if last < 0
    warning('Bicopter:SimulationStopped','%s original model stopped at %g Hz, %.2f s into the stage: %s. Stage marked failed.',tr.method,f,u.rows(end,3),reason);
end
if last ~= 2 || ~tr.metrics.reliable || u.j == numel(u.n)
    u.done = true;
else
    u.stageStart = u.stageStart+u.n(u.j)*u.c.Ts; u.j = u.j+1; u.k = 0; u.rows = zeros(0,18); u.truth = zeros(0,1);
end
end
