function original_sweep_block(block)
% Level-2 S-function adapter for the original Simscape bicopter.
setup(block);
end
function setup(block)
block.NumDialogPrms=1; block.NumInputPorts=1; block.NumOutputPorts=3;
block.SetPreCompPortInfoToDefaults; block.InputPort(1).Dimensions=1;
block.InputPort(1).DatatypeID=0; block.InputPort(1).DirectFeedthrough=true;
for k=1:3, block.OutputPort(k).Dimensions=1; block.OutputPort(k).DatatypeID=0; end
q=block.DialogPrm(1).Data; block.SampleTimes=[q.c.Ts 0];
block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('Start',@start); block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Update',@update);
end
function start(b)
q=b.DialogPrm(1).Data; c=q.c; method=q.method;
if ischar(method)||isstring(method), method=find(strcmpi(string(method),string(c.methods)),1); end
if isempty(method)||method<1||method>numel(c.methods), error('Invalid controller method.'); end
if ~isfield(c,'original')||~isfield(c.original,'motorFullScale'), c.original.motorFullScale=5; end
[~,p,A,B,C,D,aw]=design_controllers(c);
n=ceil(c.reference.cycles./c.reference.sweepFrequencies/c.Ts-1e-10);
ud=struct('s',target_step(),'p',p,'A',A,'B',B,'C',C,'D',D,'aw',aw,'c',c,'method',method,'freq',c.reference.sweepFrequencies,'n',n,'j',1,'k',0,'rows',zeros(0,18),'done',false,'last',-1,'pending',[],'out',[0 0 1]);
ud.stages={}; ud.truth=zeros(0,1); ud.lastAngle=NaN; ud.stageStart=0; ud.started=tic;
set_param(b.BlockHandle,'UserData',ud);
end
function outputs(b)
u=get_param(b.BlockHandle,'UserData'); t=b.CurrentTime; tick=round(t/u.c.Ts);
if tick==u.last, z=u.out; else
 if u.done, z=[0 0 1]; elseif u.k>=u.n(u.j), z=[0 0 1]; else
  c=u.c; f=u.freq(u.j); angle=b.InputPort(1).Data;
  a=zeros(1,3); a(c.sensor.accelAxis)=c.sensor.accelSign*9.807*sin(angle+c.sensor.angleOffset); o=setdiff(1:3,c.sensor.accelAxis); a(o(2))=9.807*cos(angle+c.sensor.angleOffset);
  adc=(c.battery.nominal-c.battery.offset)/c.battery.dividerRatio/c.battery.adcReference*c.battery.adcCounts;
  if ~isfinite(u.lastAngle) % Calibrate at the model's actual starting angle.
   for i=1:ceil((c.sensor.calibrationTime+.2)/c.Ts)
    [u.s,~,~]=target_step(u.s,a,zeros(1,3),adc,[1 u.method f c.reference.amplitude 1 0 0 0],1,u.p,u.A,u.B,u.C,u.D,u.aw);
   end
   u.lastAngle=angle;
  end
  rate=(angle-u.lastAngle)/c.Ts;
  gyro=zeros(1,3); gyro(c.sensor.gyroAxis)=c.sensor.gyroSign*rate;
  duration=c.reference.cycles/f;
  [s,pwm,row]=target_step(u.s,a,gyro,adc,[1 u.method f c.reference.amplitude sum(u.n)*c.Ts duration 0 1],1,u.p,u.A,u.B,u.C,u.D,u.aw);
  u.pending={tick,s,row,angle}; ref=row(4); z=[(pwm(1)-pwm(2))*c.original.motorFullScale/(2*255) ref 0];
 end
 u.last=tick; u.out=z; set_param(b.BlockHandle,'UserData',u);
end
b.OutputPort(1).Data=z(1); b.OutputPort(2).Data=z(2); b.OutputPort(3).Data=z(3);
end
function update(b)
u=get_param(b.BlockHandle,'UserData'); if isempty(u.pending), return; end
v=u.pending; u.pending=[]; u.s=v{2}; u.lastAngle=v{4}; u.k=u.k+1; row=v{3}; row(3)=(u.k-1)*u.c.Ts; u.rows(end+1,:)=row; u.truth(end+1,1)=v{4};
[status,reason]=simulation_stop(row(12),v{4},u.started,u.c.sim.originalTimeout,u.c);
if status~=2 || u.k>=u.n(u.j), u=finish_original_stage(u,status,reason); end
set_param(b.BlockHandle,'UserData',u);
end
