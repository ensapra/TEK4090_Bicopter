function trial = hardware_session(c,method,frequency,repeat,duration,amplitude)
if nargin < 6, amplitude = 0; end
if nargin < 2, method = 0; end
if method ~= 0
    c = hardware_config(c);
    [~,p] = design_controllers(c);
end
fprintf('Connecting to %s:%d...\n',c.hardware.ip,c.hardware.port);
tcp = tcpclient(c.hardware.ip,c.hardware.port,'ConnectTimeout',c.hardware.connectTimeout,'Timeout',c.hardware.timeout,'ByteOrder','little-endian');
if method == 0
    stop_target(tcp);
    trial = [];
    return
end
cleanup = onCleanup(@() stop_target(tcp));

sweep = isempty(frequency);
if sweep
    frequencies = c.reference.sweepFrequencies;
    frequency = frequencies(1);
    stageDurations = c.reference.cycles./frequencies;
    duration = sum(stageDurations)+numel(frequencies)*(c.hardware.timeout+1);
end
id = randi([1 2^20]);
command = single([id method frequency c.reference.amplitude duration 0 amplitude 0]);
if sweep, command(6) = single(stageDurations(1)); end
wait_for_board(tcp,command,c,p.BuildID);

if sweep
    trial = receive_sweep(tcp,command,c,method,repeat,frequencies,stageDurations);
else
    trial = receive_trial(tcp,command,c,method,frequency,repeat,duration);
    clear cleanup
end
end

function wait_for_board(tcp,command,c,buildID)
write(tcp,command,'single');
lastSend = tic;
started = tic;
buffer = zeros(1,18);
records = 0;
matched = false;
while toc(started) < c.sensor.calibrationTime+5
    lastSend = heartbeat(tcp,command,lastSend,c.hardware.heartbeat);
    rows = receive_rows(tcp);
    if ~isempty(rows)
        records = records+size(rows,1);
        if ~matched, buffer = rows(end,:); end
        project = rows(rows(:,18) == buildID,:);
        if ~isempty(project)
            if ~matched, fprintf('Project telemetry received. Waiting for gyro calibration...\n'); end
            matched = true;
            buffer = project(end,:);
            if buffer(12) == 1, return; end
        end
    end
    pause(0.005);
end
bytes = records*18*8+tcp.NumBytesAvailable;
if bytes == 0
    error('bicopter:Telemetry','Connected to %s:%d but received no telemetry. Check that %s is running and close any other MATLAB TCP client.', ...
        c.hardware.ip,c.hardware.port,c.hardware.model);
elseif records == 0
    error('bicopter:Telemetry','Received %d bytes. Each telemetry record needs 144 bytes. Check that %s is deployed.',bytes,c.hardware.model);
elseif ~matched
    error('bicopter:TargetParameters','Board settings ID %.0f differs from MATLAB ID %.0f. Rebuild and deploy %s.',buffer(18),buildID,c.hardware.model);
end
error('bicopter:Calibration','Calibration incomplete after %d records. Status %g, gyro %.3f deg/s, accelerometer angle %.2f deg. Hold the arm still for %.1f s with gyro below %.2f deg/s.', ...
    records,buffer(12),rad2deg(buffer(6)),rad2deg(buffer(14)),c.sensor.calibrationTime,rad2deg(c.sensor.stationaryRate));
end

function trial = receive_trial(tcp,command,c,method,frequency,repeat,duration)
command(8) = 1;
id = command(1);
write(tcp,command,'single');
lastSend = tic;
lastReceive = tic;
timer = tic;
rows = zeros(ceil((duration+c.hardware.timeout+2)/c.Ts),18);
count = 0;
try
    while toc(timer) < duration+c.hardware.timeout+1
        lastSend = heartbeat(tcp,command,lastSend,c.hardware.heartbeat);
        incoming = receive_rows(tcp);
        if ~isempty(incoming)
            lastReceive = tic;
            incoming = incoming(incoming(:,2) == id,:);
            rows(count+(1:size(incoming,1)),:) = incoming;
            count = count+size(incoming,1);
            if ~isempty(incoming) && (any(incoming(:,12) < 0) || incoming(end,12) == 1), break; end
        end
        if toc(lastReceive) > c.hardware.timeout, error('bicopter:Telemetry','Telemetry lost; stopping the run.'); end
        pause(0.002);
    end
catch problem
    save_interrupted(rows(1:count,:),c,command,problem);
    rethrow(problem)
end
hostDuration = toc(timer);
rows = rows(1:count,:);
stop_target(tcp);
if isempty(rows), error('bicopter:Telemetry','No trial data received.'); end
terminal = rows(end,:);
active = rows(:,12) == 2;
if terminal(12) < 0, active(end) = true; end
rows = rows(active,:);
if isempty(rows), error('bicopter:HardwareStopped','Target did not start the run (status %g).',terminal(12)); end
trial = hardware_trial(c,method,frequency,repeat,duration);
trial.hostDuration = hostDuration;

trial.terminalStatus = terminal(12);
[trial.data,trial.metrics] = trial_data(rows,c,trial);
end

function lastSend = heartbeat(tcp,command,lastSend,interval)
if toc(lastSend) >= interval
    write(tcp,command,'single');
    lastSend = tic;
end
end

function rows = receive_rows(tcp)
n = floor(tcp.NumBytesAvailable/(18*8));
rows = zeros(0,18);
if n > 0, rows = reshape(read(tcp,n*18,'double'),18,n)'; end
end

function stop_target(tcp)
try
    write(tcp,zeros(1,8,'single'),'single');
catch
end
end


function trials = receive_sweep(tcp,command,c,method,repeat,frequencies,stageDurations)
command(8) = 1;
id = command(1);
lastReceive = tic;
trials = cell(1,numel(frequencies));
firstBoardTime = NaN;
for j = 1:numel(frequencies)
    f = frequencies(j);
    duration = stageDurations(j);
    command(3) = single(f);
    command(6) = single(duration);
    write(tcp,command,'single');
    lastSend = tic;
    stageClock = tic;
    stageRows = zeros(0,18);
    stageTime0 = NaN;
    firstActiveWall = [];
    try
        while toc(stageClock) < duration+c.hardware.timeout+1
            lastSend = heartbeat(tcp,command,lastSend,c.hardware.heartbeat);
            incoming = receive_rows(tcp);
            if ~isempty(incoming)
                incoming = incoming(incoming(:,2)==id,:);
                if ~isempty(incoming), lastReceive = tic; end
                faults = incoming(incoming(:,12)<0,:);
                onFrequency = abs(incoming(:,17)-double(command(3))) < 2*eps(command(3));
                matched = incoming(incoming(:,12)==2 & onFrequency,:);
                complete = false;
                if ~isempty(matched)
                    if isempty(firstActiveWall), firstActiveWall = tic; end
                    if isnan(stageTime0)
                        stageTime0 = matched(1,1);
                    end
                    stageRows = [stageRows; matched]; %#ok<AGROW>
                    complete = matched(end,1)-stageTime0 >= duration-c.Ts-1e-8;
                end
                if ~isempty(faults)
                    stageRows = [stageRows; faults]; %#ok<AGROW>
                    break
                end
                if complete, break; end
            end
            if toc(lastReceive) > c.hardware.timeout
                error('bicopter:Telemetry','Telemetry lost during frequency sweep.');
            end
            pause(0.002);
        end
    catch problem
        save_interrupted(stageRows,c,command,problem,trials);
        rethrow(problem)
    end
    if isempty(stageRows)
        problem = MException('bicopter:Telemetry','No telemetry received for sweep stage %d at %.6g Hz.',j,f);
        save_interrupted(stageRows,c,command,problem,trials);
        throw(problem)
    end
    if isnan(stageTime0), stageTime0 = stageRows(1,1); end
    if isnan(firstBoardTime), firstBoardTime = stageTime0; end
    % Keep fault rows even after the stage ends.
    elapsed = stageRows(:,1)-stageTime0;
    faultMask = stageRows(:,12)<0;
    keep = (~faultMask & elapsed>=-1e-8 & elapsed<duration-1e-8) | faultMask;
    rows = stageRows(keep,:);
    rows(:,3) = max(0,rows(:,1)-stageTime0);
    trial = hardware_trial(c,method,f,repeat,duration);
    trial.sweepStart = stageTime0-firstBoardTime;
    trial.stage = j;
    trial.hostDuration = duration;
    if ~isempty(firstActiveWall), trial.hostDuration = toc(firstActiveWall)+c.Ts; end
    trial.terminalStatus = stageRows(end,12);
    [trial.data,trial.metrics] = trial_data(rows,c,trial);
    trials{j} = trial;
    if ~trial.metrics.reliable || trial.terminalStatus < 0
        trials = trials(1:j);
        break
    end
end
stop_target(tcp);
end

function save_interrupted(rows,c,command,problem,trials)
if ~isfolder(c.output), mkdir(c.output); end
timestamp = char(datetime('now','Format','yyyyMMdd_HHmmss'));
file = fullfile(c.output,['interrupted_' timestamp '.mat']);
record = struct('rows',rows,'c',c,'command',command,'problem',problem);
if nargin == 5, record.trials = trials; end
save(file,'-struct','record');
end

function trial = hardware_trial(c,method,frequency,repeat,duration)
name = "IDENTIFICATION";
if method <= numel(c.methods), name = c.methods(method); end
trial = struct('method',name,'frequency',frequency,'repeat',repeat,'scenario',1, ...
    'unlimited',false,'source',"hardware",'duration',duration);
end
