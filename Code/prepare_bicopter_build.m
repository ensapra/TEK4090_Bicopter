function prepare_bicopter_build()
% Optional shortcut. Opening the model directly also sets up local builds.
% This changes session-wide Simulink output folders.
% No model is saved, compiled or uploaded.
root = fileparts(mfilename('fullpath'));
models = fullfile(root,'models');
name = 'Bicopter_Project_Hardware';
model = fullfile(models,[name '.slx']);
if bdIsLoaded(name) && ~strcmpi(get_param(name,'FileName'),model)
    error('Bicopter:OtherCheckout','A different copy of %s is already loaded.',name);
end
addpath(root,fullfile(root,'shared'));
open_system(model);
end
