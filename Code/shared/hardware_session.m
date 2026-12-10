function trial = hardware_session(c,method,frequency,repeat,duration,amplitude)
if nargin < 6, amplitude = 0; end
if nargin < 2, method = 0; end
if method ~= 0, [~,p] = design_controllers(c); end
fprintf('Connecting to %s:%d...\n',c.hardware.ip,c.hardware.port);
tcp = tcpclient(c.hardware.ip,c.hardware.port,'ConnectTimeout',c.hardware.connectTimeout,'Timeout',c.hardware.timeout,'ByteOrder','little-endian');
if method == 0, stop_target(tcp); trial = []; return; end
cleanup = onCleanup(@() stop_target(tcp));

id = randi([1 2^20]);
command = single([id method frequency c.reference.amplitude duration 0 amplitude 0]);
write(tcp,command,'single');
lastSend = tic;
wait = tic;
buffer = zeros(1,18);
ready = false;
records = 0;
matched = false;
while toc(wait) < c.sensor.calibrationTime+5
    if toc(lastSend) >= c.hardware.heartbeat, write(tcp,command,'single'); lastSend = tic; end
    rows = receive_rows(tcp);
    if ~isempty(rows)
        records = records+size(rows,1);
        if ~matched, buffer = rows(end,:); end
        project = rows(rows(:,18) == p.BuildID,:);
        if ~isempty(project)
            if ~matched, fprintf('Project telemetry received. Waiting for gyro calibration...\n'); end
            matched = true;
            buffer = project(end,:);
            if buffer(12) == 1, ready = true; break; end
        end
    end
    pause(0.005);
end
if ~ready
    bytes = records*18*8+tcp.NumBytesAvailable;
    if bytes == 0, error('bicopter:Telemetry','TCP connected to %s:%d, but the server sent 0 bytes. The receive loop has no telemetry to decode. Confirm %s is deployed and running, and close any other MATLAB TCP client.',c.hardware.ip,c.hardware.port,c.hardware.model); end
    if records == 0, error('bicopter:Telemetry','TCP connected and received %d bytes, but a project record needs 144 bytes. Confirm the deployed model is %s.',bytes,c.hardware.model); end
    if ~matched, error('bicopter:TargetParameters','Received %d bytes, but board settings differ from MATLAB (board signature %.0f; expected %.0f). In %s, click Build, Deploy & Start to load the current bicopter_config.m settings, then rerun this test.',bytes,buffer(18),p.BuildID,c.hardware.model); end
    error('bicopter:Calibration','Project telemetry is arriving (%d records), but calibration is incomplete. Status %g, gyro %.3f deg/s, accelerometer angle %.2f deg. Keep the arm stationary. Current calibration settings: %.1f s and raw gyro below %.2f deg/s.',records,buffer(12),rad2deg(buffer(6)),rad2deg(buffer(14)),c.sensor.calibrationTime,rad2deg(c.sensor.stationaryRate));
end
command(8) = 1;
write(tcp,command,'single');
lastSend = tic;
lastReceive = tic;
timer = tic;
rows = zeros(ceil((duration+c.hardware.timeout+2)/c.Ts),18);
count = 0;
try
    while toc(timer) < duration+c.hardware.timeout+1
        if toc(lastSend) >= c.hardware.heartbeat, write(tcp,command,'single'); lastSend = tic; end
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
    rows = rows(1:count,:);
    if ~isfolder(c.output), mkdir(c.output); end
    file = fullfile(c.output,['interrupted_' char(datetime('now','Format','yyyyMMdd_HHmmss')) '.mat']);
    save(file,'rows','c','command','problem');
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
trial.method = "IDENTIFICATION";
if method <= 3, trial.method = c.methods(method); end
trial.frequency = frequency;
trial.repeat = repeat;
trial.scenario = 1;
trial.unlimited = false;
trial.source = "hardware";
trial.duration = duration;
trial.hostDuration = hostDuration;

trial.terminalStatus = terminal(12);
[trial.data,trial.metrics] = trial_data(rows,c,trial);
clear cleanup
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

