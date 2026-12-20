function hardware_settings(model)
% Refresh the parameters used by the Arduino diagram's load/init callbacks.
c = hardware_config(bicopter_config());
[~,p,A,B,C,D,aw] = design_controllers(c);
workspace = get_param(model,'ModelWorkspace');
names = {'board_p','board_A','board_B','board_C','board_D','board_aw','board_Ts'};
values = {p,A,B,C,D,aw,c.Ts};
for k = 1:numel(names), assignin(workspace,names{k},values{k}); end
end
