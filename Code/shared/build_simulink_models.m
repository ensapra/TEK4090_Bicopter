function path = build_simulink_models(c,hardware)
% Refresh parameters in the checked-in diagram. Edit wiring in Simulink.
if nargin < 1, c = bicopter_config(); end
if nargin < 2, hardware = false; end
name = 'Bicopter_Project_Simulation';
if hardware, name = c.hardware.model; end
root = fileparts(fileparts(mfilename('fullpath')));
path = string(fullfile(root,'models',[name '.slx']));
if ~isfile(path)
    error('Bicopter:ProjectModelMissing','Restore the checked-in model: %s',path);
end
h = load_system(path);
if hardware
    hardware_settings(h);
    set_param([name '/Command'],'serverport',num2str(c.hardware.port));
    set_param([name '/Telemetry'],'serverport',num2str(c.hardware.port));
    set_param([name '/Battery ADC'],'pinNumber',c.battery.pin);
else
    [~,p,A,B,C,D,aw] = design_controllers(c);
    [Ap,Bp,x0] = plant_model(c.model,c.Ts);
    duration = c.reference.cycles/c.sim.frequency;
    other = setdiff(1:3,c.sensor.accelAxis);
    settings = struct('p',p,'A',A,'B',B,'C',C,'D',D,'aw',aw, ...
        'Ap',Ap,'Bp',Bp,'Cp',eye(2,numel(x0)),'x0',x0,'Ts',c.Ts, ...
        'otherAxis',other(2),'batteryADC',simulated_adc_value(c.battery.nominal,c), ...
        'command',[1 c.sim.method c.sim.frequency c.reference.amplitude duration 0 0 0], ...
        'startTime',c.sensor.calibrationTime+0.2,'stopTime',c.sensor.calibrationTime+0.3+duration);
    workspace = get_param(h,'ModelWorkspace');
    for field = string(fieldnames(settings))'
        assignin(workspace,"sim_"+field,settings.(field));
    end
    set_param(h,'SimulationCommand','update');
end
save_system(h,path);
fprintf('Updated %s\n',path);
end
