function check_horizontal_start
% Offline test of the hardware state machine. No network or motor connection.
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
c = hardware_config(bicopter_config());
[~,p,A,B,C,D,aw] = design_controllers(c);
args = {p,A,B,C,D,aw};
cmd = single([123 1 c.reference.sweepFrequencies(1) c.reference.amplitude 40 0 0 0]);
arm = cmd; arm(8) = 1;
N = round(p.calibrationTime/p.Ts);
g = [0 0 0];
acc = @(deg) 9.807*[sind(deg) 0 cosd(deg)];
for deg = [0 2.3 -2.3 7 -47]
    s = target_step();
    for k = 1:N
        [s,u,row] = target_step(s,acc(deg),g,750,cmd,1,args{:});
        assert(all(u==0));
        if k<N, assert(row(12)==0); end
    end
    if abs(deg)>5
        assert(row(12)==-3 && ~s.calibrated);
        [~,u,row] = target_step(s,acc(deg),g,750,arm,1,args{:});
        assert(all(u==0) && row(12)<0);
        continue
    end
    assert(row(12)==1 && abs(rad2deg(row(4))-deg)<1e-6);
    [started,~,row] = target_step(s,acc(deg),g,750,arm,1,args{:});
    assert(row(12)==2 && abs(row(5))<1e-6 && row(4)>0);
    [~,u,row] = target_step(s,acc(deg),[0 1 0],750,arm,1,args{:});
    assert(all(u==0) && row(12)==-6);
    [~,u,row] = target_step(s,acc(deg+3),g,750,arm,1,args{:});
    assert(all(u==0) && row(12)==-6);
    [~,u,row] = target_step(s,acc(deg),g,750,arm+[1 zeros(1,7)],1,args{:});
    assert(all(u==0) && row(12)==-6);
    for k=1:ceil(p.watchdog/p.Ts)+2
        [started,u,row] = target_step(started,acc(deg),g,750,arm,0,args{:});
    end
    assert(row(12)==-1 && all(u==0));
end
% A slow drift must invalidate calibration even when the gyro reads zero.
s = target_step();
for k=1:N
    [s,u,row] = target_step(s,acc(2*k/N),g,750,cmd,1,args{:});
    assert(all(u==0) && row(12)==0);
end
% Explicit two-stop mode still goes to phase 3.
args{1}.zeroing.horizontal = false;
s = target_step();
for k=1:N
    [s,~,~] = target_step(s,acc(47),g,750,cmd,1,args{:});
end
[~,~,row] = target_step(s,acc(47),g,750,arm,1,args{:});
assert(row(12)==3);
fprintf('Horizontal calibration checks passed, build %.0f\n',p.BuildID);
end
