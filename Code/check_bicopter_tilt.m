function correlation = check_bicopter_tilt()
% Disconnect motor power, leave the Arduino powered, and hold the arm still.
% This check sends only the existing all-zero disarm packet.
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
c = hardware_config(bicopter_config());
[~,p] = design_controllers(c);
% Wi-Fi may be reachable before the board starts listening on TCP.
fprintf('Connecting to %s:%d (up to 30 seconds)...\n',c.hardware.ip,c.hardware.port);
connectStarted = tic;
while true
    try
        tcp = tcpclient(c.hardware.ip,c.hardware.port, ...
            'ConnectTimeout',min(c.hardware.connectTimeout,max(1,30-toc(connectStarted))), ...
            'Timeout',c.hardware.timeout,'ByteOrder','little-endian');
        break
    catch problem
        if toc(connectStarted) >= 29
            error('bicopter:TiltConnect', ...
                'Cannot reach %s:%d. Check board power, Wi-Fi and firmware. Last error: %s', ...
                c.hardware.ip,c.hardware.port,problem.message);
        end
        pause(1);
    end
end
stop = zeros(1,8,'single');
fprintf('Let the arm rest on one side for calibration.\n');
started = tic;
ready = false;
rows = zeros(0,18);
while toc(started) < c.sensor.calibrationTime+16
    write(tcp,stop,'single');
    pause(0.1);
    n = floor(tcp.NumBytesAvailable/(18*8));
    if n == 0, continue; end
    data = reshape(read(tcp,n*18,'double'),18,n)';
    assert(all(data(:,18)==p.BuildID),'Unexpected firmware. Expected build %.0f.',p.BuildID);
    assert(all(all(data(:,9:10)==0)) && all(ismember(data(:,12),[0 1])), ...
        'Expected disarmed telemetry with zero PWM.');
    if ~ready && data(end,12)==1
        ready = true;
        fprintf('With motor power disconnected, gently rock the arm a few degrees each way for 8 seconds.\n');
        continue
    end
    if ready
        rows = [rows;data]; %#ok<AGROW>
        if rows(end,1)-rows(1,1)>=8, break; end
    end
end
clear tcp
assert(~isempty(rows) && rows(end,1)-rows(1,1)>=8,'Incomplete calibrated telemetry.');
dt = diff(rows(:,1));
assert(all(dt>0 & dt<1.5*c.Ts),'Discontinuous telemetry. Repeat the check.');
rateAngle = cumsum([0;rows(2:end,6).*dt]);
tilt = movmean(rows(:,14),round(0.1/c.Ts));
assert(max(rateAngle)-min(rateAngle)>deg2rad(4) && max(tilt)-min(tilt)>deg2rad(4), ...
    'Insufficient movement to check both sensors.');
R = corrcoef(tilt,rateAngle);
correlation = R(1,2);
fprintf('Accelerometer and integrated gyro correlation: %.3f\n',correlation);
assert(correlation>0.8,'Sensor direction check inconclusive or failed. Check mounting before powered tests.');
fprintf('Sensor directions agree. This does not test motor polarity.\n');
end
