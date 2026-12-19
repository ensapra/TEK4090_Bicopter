function paths = build_simulink_models(c,hardware)
if nargin < 1, c = bicopter_config(); end
if nargin < 2, hardware = false; end
[~,p,A,B,C,D,aw] = design_controllers(c);
fields = fieldnames(p);
values = cell(size(fields));
for j = 1:numel(fields), values{j} = sprintf('''%s'',%s',fields{j},mat2str(p.(fields{j}),17)); end
parameters = ['struct(' strjoin(values,',') ')'];
root = fileparts(fileparts(mfilename('fullpath')));
if ~isfolder(fullfile(root,'models')), mkdir(fullfile(root,'models')); end
name = 'Bicopter_Project_Simulation';
if hardware, name = c.hardware.model; end
if bdIsLoaded(name), save_system(name); close_system(name,0); end
path = fullfile(root,'models',[name '.slx']);
existing = isfile(path);
if existing, load_system(path); Simulink.BlockDiagram.deleteContents(name); else, new_system(name); end
set_param(name,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep',num2str(c.Ts,17),'StopTime',num2str(c.sensor.calibrationTime+0.3+c.reference.cycles/c.sim.frequency));
add_block('simulink/User-Defined Functions/MATLAB Function',[name '/Control and safety'],'Position',[460 100 640 250]);
script = sprintf('function [pwm,telemetry] = step(accel,gyro,adc,command,fresh)\npersistent s\nif isempty(s), s = target_step(); end\np = %s;\nA = reshape(%s,%s);\nB = reshape(%s,%s);\nC = reshape(%s,%s);\nD = reshape(%s,%s);\naw = %s;\n[s,pwm,telemetry] = target_step(s,accel,gyro,adc,command,fresh,p,A,B,C,D,aw);\nend',parameters,mat2str(A(:)',17),mat2str(size(A)),mat2str(B(:)',17),mat2str(size(B)),mat2str(C(:)',17),mat2str(size(C)),mat2str(D(:)',17),mat2str(size(D)),mat2str(aw,17));
set_chart([name '/Control and safety'],script);
if hardware
    source = fullfile(root,'..','Experiments','Bicopter_Hardware_Experiments','Bicopter_OpenLoop.slx');
    load_system(source);
    original = 'Bicopter_OpenLoop';
    if ~existing
        cfg = getActiveConfigSet(original);
        attachConfigSet(name,copy(cfg),true);
        configs = getConfigSets(name);
        setActiveConfigSet(name,configs{end});
    end
    set_param(name,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep',num2str(c.Ts,17),'StopTime','inf');
    add_block([original '/WiFi TCP//IP Receive'],[name '/Command'],'Position',[30 290 190 355]);
    set_param([name '/Command'],'DataType_','single','DataSize_','8','SampleTime_',num2str(c.Ts),'BlockingMode_','off','serverport',num2str(c.hardware.port));
    add_block([original '/WiFi TCP//IP Send'],[name '/Telemetry'],'Position',[850 270 1000 335]);
    set_param([name '/Telemetry'],'serverport',num2str(c.hardware.port));
    add_block([original '/Bicopter/LSM6DS3 IMU Sensor'],[name '/IMU'],'Position',[30 40 210 120]);
    set_param([name '/IMU'],'IsActiveAngularRate','on','GyroscopeODR','208 Hz','SampleTime',num2str(c.Ts));
    add_block('arduinolib/Analog Input',[name '/Battery ADC'],'Position',[40 180 180 225]);
    set_param([name '/Battery ADC'],'pinNumber',c.battery.pin,'SampleTime',num2str(c.Ts));
    add_block([original '/Bicopter/PWM'],[name '/Right PWM'],'Position',[850 60 1000 100]);
    add_block([original '/Bicopter/PWM1'],[name '/Left PWM'],'Position',[850 135 1000 175]);
    add_block([original '/Direction'],[name '/Motor direction'],'Position',[460 385 620 450]);
    add_block('simulink/Sources/Constant',[name '/Right direction'],'Value','false','OutDataTypeStr','boolean','Position',[290 375 330 405]);
    add_block('simulink/Sources/Constant',[name '/Left direction'],'Value','true','OutDataTypeStr','boolean','Position',[290 435 330 465]);
    add_line(name,'Right direction/1','Motor direction/1','autorouting','on');
    add_line(name,'Left direction/1','Motor direction/2','autorouting','on');
    add_block('simulink/Signal Routing/Demux',[name '/Motor channels'],'Outputs','2','Position',[700 70 705 180]);
    add_block('simulink/Signal Attributes/Data Type Conversion',[name '/Right uint8'],'OutDataTypeStr','uint8','Position',[745 60 795 100]);
    add_block('simulink/Signal Attributes/Data Type Conversion',[name '/Left uint8'],'OutDataTypeStr','uint8','Position',[745 135 795 175]);
    add_line(name,'Control and safety/1','Motor channels/1','autorouting','on');
    add_line(name,'Motor channels/1','Right uint8/1','autorouting','on');
    add_line(name,'Motor channels/2','Left uint8/1','autorouting','on');
    add_line(name,'Right uint8/1','Right PWM/1','autorouting','on');
    add_line(name,'Left uint8/1','Left PWM/1','autorouting','on');
    add_line(name,'Control and safety/2','Telemetry/1','autorouting','on');
    add_line(name,'IMU/1','Control and safety/1','autorouting','on');
    add_line(name,'IMU/2','Control and safety/2','autorouting','on');
    add_line(name,'Battery ADC/1','Control and safety/3','autorouting','on');
    add_line(name,'Command/1','Control and safety/4','autorouting','on');
    add_line(name,'Command/2','Control and safety/5','autorouting','on');
else
    [Ap,Bp,x0] = plant_model(c.model,c.Ts);
    add_block('simulink/Discrete/Discrete State-Space',[name '/Motor lag and arm'],'A',mat2str(Ap,17),'B',mat2str(Bp,17),'C',mat2str(eye(2,numel(x0))),'D','zeros(2)','InitialCondition',mat2str(x0,17),'SampleTime',num2str(c.Ts),'Position',[840 65 990 140]);
    add_block('simulink/Sources/Constant',[name '/Gravity offset'],'Value','1','Position',[700 150 730 180]);
    add_block('simulink/Signal Routing/Mux',[name '/Plant inputs'],'Inputs','2','Position',[805 80 810 125]);
    add_block('simulink/User-Defined Functions/MATLAB Function',[name '/PWM difference'],'Position',[700 70 780 120]);
    set_chart([name '/PWM difference'],sprintf('function u = difference(pwm)\nu = pwm(1)-pwm(2)-%s;\nend',mat2str(2*c.motor.trim,17)));
    add_block('simulink/User-Defined Functions/MATLAB Function',[name '/Ideal IMU'],'Position',[170 20 320 80]);
    other = setdiff(1:3,c.sensor.accelAxis);
    script = sprintf('function [accel,gyro] = sensors(x)\naccel = zeros(1,3);\ngyro = zeros(1,3);\naccel(%d) = %s*9.807*sin(x(1)+%s);\naccel(%d) = 9.807*cos(x(1)+%s);\ngyro(%d) = %s*x(2);\nend',c.sensor.accelAxis,mat2str(c.sensor.accelSign),mat2str(c.sensor.angleOffset,17),other(2),mat2str(c.sensor.angleOffset,17),c.sensor.gyroAxis,mat2str(c.sensor.gyroSign));
    set_chart([name '/Ideal IMU'],script);
    add_block('simulink/Sources/Constant',[name '/Battery ADC'],'Value',mat2str((c.battery.nominal-c.battery.offset)/c.battery.dividerRatio/c.battery.adcReference*c.battery.adcCounts,17),'Position',[250 150 340 185]);
    add_block('simulink/Sources/Digital Clock',[name '/Clock'],'SampleTime',num2str(c.Ts),'Position',[30 295 80 325]);
    add_block('simulink/User-Defined Functions/MATLAB Function',[name '/Trial command'],'Position',[170 270 330 340]);
    cmd = [1 c.sim.method c.sim.frequency c.reference.amplitude c.reference.cycles/c.sim.frequency 0 0 0];
    set_chart([name '/Trial command'],sprintf('function command = command_at_time(t)\ncommand = %s;\ncommand(8) = double(t >= %s);\nend',mat2str(cmd,17),mat2str(c.sensor.calibrationTime+0.2,17)));
    add_block('simulink/Sources/Constant',[name '/Fresh command'],'Value','1','Position',[285 365 320 395]);
    add_block('simulink/Sinks/To Workspace',[name '/Telemetry'],'VariableName','telemetry','SaveFormat','Array','Position',[800 235 960 280]);
    add_line(name,'Control and safety/1','PWM difference/1','autorouting','on');
    add_line(name,'PWM difference/1','Plant inputs/1','autorouting','on');
    add_line(name,'Gravity offset/1','Plant inputs/2','autorouting','on');
    add_line(name,'Plant inputs/1','Motor lag and arm/1','autorouting','on');
    add_line(name,'Motor lag and arm/1','Ideal IMU/1','autorouting','on');
    add_line(name,'Ideal IMU/1','Control and safety/1','autorouting','on');
    add_line(name,'Ideal IMU/2','Control and safety/2','autorouting','on');
    add_line(name,'Battery ADC/1','Control and safety/3','autorouting','on');
    add_line(name,'Clock/1','Trial command/1','autorouting','on');
    add_line(name,'Trial command/1','Control and safety/4','autorouting','on');
    add_line(name,'Fresh command/1','Control and safety/5','autorouting','on');
    add_line(name,'Control and safety/2','Telemetry/1','autorouting','on');
end
if hardware
    hardware_settings(name,true);
    save_system(name,path);
end
set_param(name,'SimulationCommand','update');
if ~hardware, set_param(name,'PostLoadFcn',sprintf('addpath(fullfile(fileparts(fileparts(get_param(''%s'',''FileName''))),''shared''));',name)); end
save_system(name,path);
paths = string(path);
fprintf('Created %s\n',path);
end

function set_chart(path,script)
rt = sfroot;
chart = rt.find('-isa','Stateflow.EMChart','Path',path);
chart.Script = script;
end


