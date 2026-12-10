function hardware_settings(model,install)
if nargin < 2, install = false; end
c = bicopter_config();
[~,p,A,B,C,D,aw] = design_controllers(c);
workspace = get_param(model,'ModelWorkspace');
names = {'board_p','board_A','board_B','board_C','board_D','board_aw','board_Ts'};
values = {p,A,B,C,D,aw,c.Ts};
for k = 1:numel(names), assignin(workspace,names{k},values{k}); end
if ~install, return; end

rt = sfroot;
chart = rt.find('-isa','Stateflow.EMChart','Path',[model '/Control and safety']);
chart.Script = sprintf('function [pwm,telemetry] = step(accel,gyro,adc,command,fresh)\npersistent s\nif isempty(s), s = target_step(); end\n[s,pwm,telemetry] = target_step(s,accel,gyro,adc,command,fresh,board_p,board_A,board_B,board_C,board_D,board_aw);\nend');
for k = 1:6
    data = chart.find('-isa','Stateflow.Data','Name',names{k});
    if isempty(data), data = Stateflow.Data(chart); data.Name = names{k}; end
    data.Scope = 'Parameter';
    data.Tunable = false;
end
set_param(model,'FixedStep','board_Ts');
set_param([model '/Command'],'SampleTime_','board_Ts');
set_param([model '/IMU'],'SampleTime','board_Ts');
set_param([model '/Battery ADC'],'SampleTime','board_Ts');
callback = sprintf('addpath(fullfile(fileparts(fileparts(get_param(''%s'',''FileName''))),''shared'')); hardware_settings(''%s'');',model,model);
set_param(model,'PostLoadFcn',callback,'InitFcn',callback);
end
