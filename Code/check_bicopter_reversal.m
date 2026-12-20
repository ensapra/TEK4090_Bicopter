function check_bicopter_reversal()
% Offline regression for the recorded rig mounting. No board connection.
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
c = bicopter_config(); % Starts level, so without the hardware zeroing.
[~,p,A,B,C,D,aw] = design_controllers(c);
[F,G,x0] = plant_model(c.model,c.Ts);
frequency = 0.01;
amplitude = deg2rad(10);
N = round(1/(frequency*c.Ts));
for mode = 1:2
    x = x0;
    s = target_step();
    cmd = [1 mode frequency amplitude 5/frequency 5/frequency 0 0];
    for k = 1:ceil(p.calibrationTime/p.Ts)+1
        [s,~,~] = target_step(s,[0 0 9.807],[0 0 0],750,cmd,1,p,A,B,C,D,aw);
    end
    assert(s.calibrated,'Stationary gyro calibration failed.');
    cmd(8) = 1;
    angle = zeros(N,1);
    for k = 1:N
        % Do not derive raw sensor signs from the settings under test.
        accel = 9.807*[sin(x(1)) 0 cos(x(1))];
        gyro = [0 -x(2) 0];
        [s,~,row] = target_step(s,accel,gyro,750,cmd,1,p,A,B,C,D,aw);
        angle(k) = x(1);
        assert(row(12)==2 && abs(x(1))<p.angle,'%s stopped or exceeded the limit at %.2f s',c.methods(mode),(k-1)*p.Ts);
        assert(abs(row(6)-x(2))<1e-9,'Gyro rate disagrees with the rig angle convention.');
        x = F*x + G*[row(8);1];
    end
    assert(abs(angle(N/2)-amplitude)<c.criteria.tolerance && ...
        abs(angle(end)+amplitude)<c.criteria.tolerance,'Failed to reach both targets.');
    fprintf('%s range %.2f to %.2f deg, build %.0f\n',c.methods(mode), ...
        rad2deg(min(angle)),rad2deg(max(angle)),p.BuildID);
end
end
