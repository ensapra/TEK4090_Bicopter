function stages = simulate_original(method,c)
%SIMULATE_ORIGINAL Run the project controller on a temporary original-model copy.
if nargin < 2 || isempty(c)
    addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
    c = bicopter_config();
else
    addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
end
if nargin < 1 || isempty(method), method = 'PID'; end
if isstring(method), method = char(method); end
if ischar(method)
    methodIndex = find(strcmpi(string(method),string(c.methods)),1);
elseif isnumeric(method) && isscalar(method) && isfinite(method) && method == fix(method)
    methodIndex = method;
else
    methodIndex = [];
end
if isempty(methodIndex) || methodIndex < 1 || methodIndex > numel(c.methods)
    error('Bicopter:InvalidMethod','Method must be PID, LQR, or a valid method index.');
end
if ~isfield(c,'original') || ~isfield(c.original,'motorFullScale')
    c.original.motorFullScale = 5;
end
methodName = char(c.methods(methodIndex));
model = open_original_model(c,methodName,true);
stopTime = c.sensor.calibrationTime + 1 + ...
    sum(ceil(c.reference.cycles./c.reference.sweepFrequencies/c.Ts))*c.Ts;
adapter = [model '/Project Sweep Adapter'];
started = tic;
try
    % Also covers time spent compiling or stuck inside the Simscape solver.
    out = sim(model,'StopTime',num2str(stopTime,17),'TimeOut',c.sim.originalTimeout,'ReturnWorkspaceOutputs','on','CaptureErrors','on');
    failure = char(out.ErrorMessage);
    event = char(out.SimulationMetadata.ExecutionInfo.StopEvent);
catch err
    if isempty(get_param(adapter,'UserData')), rethrow(err); end
    failure = err.message; event = '';
end
ud = get_param(adapter,'UserData');
if isempty(ud) && ~isempty(failure), error('Bicopter:OriginalModelFailed','%s',failure); end
if isstruct(ud) && ~ud.done
    % The run ended outside the adapter; keep its partial stage as a failure.
    reason = failure; status = -5;
    if strcmpi(event,'Timeout') || toc(started) >= c.sim.originalTimeout
        reason = sprintf('wall-clock limit of %g s exceeded',c.sim.originalTimeout); status = -8;
    end
    if isempty(reason), reason = 'simulation ended early'; end
    if isempty(ud.rows), error('Bicopter:OriginalModelFailed','Original model stopped before its first sample: %s',reason); end
    ud = finish_original_stage(ud,status,reason);
end
if isstruct(ud) && isfield(ud,'stages')
    stages = ud.stages;
else
    stages = {};
end
stages = stages(~cellfun(@isempty,stages));
if isempty(stages)
    error('Bicopter:NoOriginalStages','The original-model simulation completed without producing any stage trials.');
end
for j = 1:numel(stages)
    verdict = 'FAIL'; if stages{j}.metrics.reliable, verdict = 'PASS'; end
    fprintf('%s original model, %.3f Hz: %s, %.0f%% of switches settled\n',methodName,stages{j}.frequency,verdict,100*stages{j}.metrics.transitionFraction);
end
save_simulation(stages,c,design_controllers(c),['original_' methodName]);
end
