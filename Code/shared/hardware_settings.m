function hardware_settings(model)
% Refresh the parameters used by the Arduino diagram's load/init callbacks.
% PostLoadFcn runs before Simulink checks for conflicting build folders.
% InitFcn also calls this function, so avoid changing paths during compilation.
if ispc && strcmp(get_param(model,'SimulationStatus'),'stopped')
    out = fullfile(getenv('LOCALAPPDATA'),'Bicopter',['R' version('-release')]);
    cache = fullfile(out,'cache');
    code = fullfile(out,'code');
    cfg = Simulink.fileGenControl('getConfig');
    if ~strcmpi(cfg.CacheFolder,cache) || ~strcmpi(cfg.CodeGenFolder,code)
        Simulink.fileGenControl('set','CacheFolder',cache, ...
            'CodeGenFolder',code,'createDir',true);
    end
end
c = hardware_config(bicopter_config());
[~,p,A,B,C,D,aw] = design_controllers(c);
workspace = get_param(model,'ModelWorkspace');
names = {'board_p','board_A','board_B','board_C','board_D','board_aw','board_Ts'};
values = {p,A,B,C,D,aw,c.Ts};
for k = 1:numel(names), assignin(workspace,names{k},values{k}); end
end
