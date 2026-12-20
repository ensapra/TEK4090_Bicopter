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
% Use the clock: randi repeats after a MATLAB restart or a seeded simulation.
id = 1+mod(floor(10*posixtime(datetime('now'))),2^24-1);
command = single([id method frequency c.reference.amplitude duration 0 amplitude 0]);
if sweep, command(6) = single(stageDurations(1)); end
zero = wait_for_board(tcp,command,c,p.BuildID);
command(8) = 1;
[first,zero] = start_run(tcp,command,c,p,zero);

if sweep
    trial = receive_sweep(tcp,command,c,method,repeat,frequencies,stageDurations,first);
    for j = 1:numel(trial), trial{j}.zeroAngle = zero; end
else
    trial = receive_trial(tcp,command,c,method,frequency,repeat,duration,first);
    trial.zeroAngle = zero;
    clear cleanup
end
end

function zero = wait_for_board(tcp,command,c,buildID)
% Stay disarmed until the board has measured where the arm rests for this run.
if c.hardware.zeroing.horizontal
    fprintf('Leave the arm resting level and still. Do not hold it.\n');
else
    fprintf('Leave the arm resting against either stop.\n');
end
fprintf('KEEP CLEAR OF THE PROPELLERS. Motors start after calibration (about %g s).\n',c.sensor.calibrationTime);
write(tcp,command,'single');
lastSend = tic;
started = tic;
id = double(command(1));
buffer = zeros(1,18);
records = 0;
matched = false;
own = zeros(0,18);
window = round(c.sensor.calibrationTime/c.Ts);
while toc(started) < c.hardware.zeroTimeout
    lastSend = heartbeat(tcp,command,lastSend,c.hardware.heartbeat);
    rows = receive_rows(tcp);
    if ~isempty(rows)
        records = records+size(rows,1);
        buffer = rows(end,:);
        project = rows(:,18) == buildID;
        matched = matched || any(project);
        % Rows from an earlier run can still be waiting. Their run ID differs.
        own = [own; rows(project & rows(:,2) == id,:)]; %#ok<AGROW>
        own = own(max(1,end-window+1):end,:);
        if ~isempty(own)
            if own(end,12) == 1
                zero = own(end,4);
                return
            elseif any(own(:,12) == -3)
                rejected = find(own(:,12) == -3,1,'last');
                if c.hardware.zeroing.horizontal
                    error('bicopter:RestAngle','Measured %.1f deg. Start level within +/-%.1f deg. Motors not started.', ...
                        rad2deg(own(rejected,4)),rad2deg(c.hardware.zeroing.horizontalLimit));
                end
                error('bicopter:RestAngle','The arm rests at %.1f deg. %s Motors not started.',rad2deg(own(rejected,17)),stop_text(-3));
            end
        end
    end
    if isempty(own) && toc(started) > c.sensor.calibrationTime+5, break; end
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
if isempty(own)
    error('bicopter:CommandIgnored','The board is running but did not take the command for this run. Motors not started. Close any other MATLAB client, restart the board and run again.');
elseif own(end,12) == -5 || any(~isfinite(own(:,6)))
    error('bicopter:Sensor','%s Motors not started.',stop_text(-5));
end
peak = max(abs(own(:,6)));
if peak >= c.sensor.stationaryRate
    error('bicopter:ArmMoving','Not ready after %.0f s because the arm kept moving (gyro up to %.2f deg/s, limit %.2f). Motors not started. Let the arm come to rest for %.0f s and run again. If it was still, the gyro bias is too large for c.sensor.stationaryRate.', ...
        toc(started),rad2deg(peak),rad2deg(c.sensor.stationaryRate),c.sensor.calibrationTime);
end
error('bicopter:ArmMoving','Not ready after %.0f s. The gyro is quiet, but the accelerometer angle drifts or does not read 1 g (now %.1f deg). Motors not started. Let the arm lie still, check the IMU and run again.', ...
    toc(started),rad2deg(own(end,14)));
end

function [first,zero] = start_run(tcp,command,c,p,zero)
% Arm the board and follow its start. Returns the first rows of the run itself.
if p.zeroing.horizontal
    fprintf('Horizontal zero correction %.2f deg.\n',rad2deg(zero));
end
fprintf('MOTORS STARTING. Keep clear of the propellers.\n');
write(tcp,command,'single');
lastSend = tic;
lastReceive = tic;
timer = tic;
status = 1;
while toc(timer) < 3*p.zeroing.timeout+c.hardware.timeout
    lastSend = heartbeat(tcp,command,lastSend,c.hardware.heartbeat);
    rows = receive_rows(tcp);
    rows = rows(rows(:,2) == command(1) & rows(:,18) == p.BuildID,:);
    if ~isempty(rows), lastReceive = tic; end
    for k = 1:size(rows,1)
        if rows(k,12) == status, continue; end
        status = rows(k,12);
        if status < 0, error('bicopter:NotStarted','%s',stop_text(status)); end
        switch status
            case 3, fprintf('Tipping the arm to its other side with one motor...\n');
            case 4, fprintf('Motors off. Measuring the other side...\n');
            case 5
                zero = rows(k,4);
                fprintf('Zero correction %.2f deg, stops at +/-%.1f deg. Lifting the arm level...\n',rad2deg(zero),rad2deg(rows(k,17)));
            case 2
                fprintf('Arm level. Starting the run.\n');
                first = rows(k:end,:);
                return
        end
    end
    if toc(lastReceive) > c.hardware.timeout, error('bicopter:Telemetry','Telemetry lost; stopping the run.'); end
    pause(0.002);
end
error('bicopter:NotStarted','The run did not start in time. Restart the board and run again.');
end

function trial = receive_trial(tcp,command,c,method,frequency,repeat,duration,first)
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
        incoming = [first;receive_rows(tcp)];
        first = [];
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
if isempty(rows), error('bicopter:HardwareStopped','The run did not start. %s',stop_text(terminal(12))); end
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


function trials = receive_sweep(tcp,command,c,method,repeat,frequencies,stageDurations,first)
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
            incoming = [first;receive_rows(tcp)];
            first = [];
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
