function [model, workDir] = open_original_model(c, method, showDiagram)
%OPEN_ORIGINAL_MODEL Open the supplied Simscape bicopter model.
%   OPEN_ORIGINAL_MODEL() opens the original tutorial model unchanged.
%   OPEN_ORIGINAL_MODEL(C,METHOD,SHOWDIAGRAM) creates a temporary working
%   copy with the project sweep adapter overlaid in memory/on disk under tempdir.
%   The archived source model and its generated data file are never edited.

sourceDir = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), ...
    'Experiments','Bicopter_Virtual_Experiments');
sourceModel = fullfile(sourceDir,'BiCopter_Model.slx');
if exist('load_system','file') == 0 && exist('load_system','builtin') == 0
    error('Bicopter:SimulinkUnavailable', ...
        'Simulink load_system is unavailable. Install/license Simulink before opening this model.');
end
if ~isfile(sourceModel)
    error('Bicopter:OriginalModelMissing','Original model not found: %s',sourceModel);
end

if nargin == 0
    model = 'BiCopter_Model';
    workDir = '';
    if ~bdIsLoaded(model)
        addpath(sourceDir);
        load_system(sourceModel);
    end
    mw = get_param(model,'ModelWorkspace');
    run(fullfile(sourceDir,'BiCopter_Model_DataFile.m'));
    mw.DataSource = 'Model File';
    assignin(mw,'smiData',smiData);
    open_system(model);
    return
end
if nargin < 2 || isempty(method), method = 'PID'; end
if nargin < 3 || isempty(showDiagram), showDiagram = true; end

% Name missing products before Simulink reports a list of broken links.
needed = {'fl_lib','Simscape';'sm_lib','Simscape Multibody';'ee_lib','Simscape Electrical';'sdl_lib','Simscape Driveline'};
missing = needed(cellfun(@(lib) exist(lib,'file') ~= 4,needed(:,1)),2);
if ~isempty(missing)
    error('Bicopter:OriginalProductsMissing', ...
        'The original model cannot run. Install: %s.',strjoin(missing,', '));
end

% Use a fresh model name and an isolated copy so an already-open original
% session cannot be changed by this project overlay.
[~,tempBase] = fileparts(tempname);
model = matlab.lang.makeValidName(['BicopterOriginal_' tempBase]);
model = model(1:min(numel(model),namelengthmax));
workDir = tempname;
mkdir(workDir);
workModel = fullfile(workDir,[model '.slx']);
copyfile(sourceModel,workModel,'f');
addpath(sourceDir);
addpath(fileparts(mfilename('fullpath')));
% The tutorial startup callback generates its own test input with idinput and
% names a data file on the author's computer. Neither is used by this sweep.
old = warning;
restore = onCleanup(@() warning(old));
for id = {'Simulink:Engine:CallbackEvalErr','MATLAB:UndefinedFunction', ...
        'Simulink:Data:WksMATLABFileNotLoadedMxError','Simulink:Data:WksCantReloadFromNonExistingFileSource'}
    warning('off',id{1});
end
load_system(workModel);
clear restore

% The imported model expects its generated smiData initializer. Run it from
% the source asset folder, then retain the original model's callbacks.
run(fullfile(sourceDir,'BiCopter_Model_DataFile.m'));
mw = get_param(model,'ModelWorkspace');
mw.DataSource = 'Model File';
% Remove only the workspace stimulus block; all physical blocks/layout remain.
stim = [model '/From Workspace'];
adapter = [model '/Project Sweep Adapter'];
stimPosition = get_param(stim,'Position');
for dst = {'Multiport Switch/4','Multiport Switch1/4'}
    dstParts = split(dst{1},'/');
    dstBlock = [model '/' dstParts{1}];
    dstPort = get_param(dstBlock,'PortHandles');
    lineHandle = get_param(dstPort.Inport(4),'Line');
    if lineHandle ~= -1
        srcPort = get_param(lineHandle,'SrcPortHandle');
        srcBlock = getfullname(get_param(srcPort,'Parent'));
        stimPort = get_param(stim,'PortHandles');
        if srcPort == stimPort.Outport(1)
            delete_line(lineHandle);
        else
            error('Bicopter:UnexpectedPortConnection', ...
                'Refusing to replace unexpected connection at %s; source is %s, port handle %g.', ...
                dst{1},srcBlock,srcPort);
        end
    end
end
if getSimulinkBlockHandle(stim) ~= -1
    delete_block(stim);
end
cfg = struct('c',c,'method',method);
assignin(mw,'projectConfig',cfg);
assignin(mw,'smiData',smiData);
% The adapter drives mode 3. Keep the tutorial controllers visible in the
% copied diagram, but do not compile their unused controller branches.
set_param([model '/SS Controller'],'Commented','on');
set_param([model '/SS Controller1'],'Commented','on');
assignin(mw,'ref',[0 0; 1 0]);

% Locate the two Multiport Switches by name and feed their fourth ports.
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',adapter, ...
    'FunctionName','original_sweep_block','Parameters','projectConfig', ...
    'Position',stimPosition);
% Pivot angle is Subsystem output port 1 (radians).
add_line(model,'Subsystem/1','Project Sweep Adapter/1','autorouting','on');
add_line(model,'Project Sweep Adapter/1','Multiport Switch/4','autorouting','on');
add_line(model,'Project Sweep Adapter/2','Multiport Switch1/4','autorouting','on');
stop = [model '/Project Sweep Stop'];
add_block('simulink/Sinks/Stop Simulation',stop,'Position',[280 425 340 455]);
add_line(model,'Project Sweep Adapter/3','Project Sweep Stop/1','autorouting','on');

% The tutorial step is 0.1 s, longer than the controller sample. Simply using
% 0.01 s lets the 1 ms Simscape input filters diverge, so use a stiff solver.
set_param(model,'SolverType','Variable-step','Solver','ode23t', ...
    'RelTol','1e-6','MaxStep',num2str(c.Ts,17));

% Select the controlled-input path used by the original model.
set_param([model '/Selectd Mode'],'Value','3');
if showDiagram, open_system(model); end
end
