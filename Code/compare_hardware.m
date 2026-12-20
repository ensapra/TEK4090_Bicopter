function comparison = compare_hardware(hardwareFile,simulationFile)
% Pair a saved Arduino sweep with a saved simulation of the same controller.
% Use the first repeat of the nominal, limited simulation as the baseline.
% With no files (or only a config), show the latest PID/LQR hardware comparison.
if nargin == 0 || isstruct(hardwareFile)
    addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
    if nargin == 0, c = bicopter_config(); else, c = hardwareFile; end
    comparison = compare_latest(c);
    return
end
hardware = load(hardwareFile,'result');
simulation = load(simulationFile,'result');
h = hardware.result;
s = simulation.result;
if h.kind ~= "hardware" || s.kind ~= "simulation"
    error('Bicopter:ComparisonSource','Provide a hardware results MAT file and a simulation results MAT file, in that order.');
end
measured = h.summary;
modelled = s.summary(s.summary.Repeat==1 & s.summary.Scenario==1 & ~s.summary.Unlimited,:);
methods = unique(measured.Method);
if ~all(ismember(methods,modelled.Method))
    error('Bicopter:ComparisonController','The simulation is missing a controller used in the hardware sweep.');
end
fields = {'amplitude','cycles','warmupCycles','sweepFrequencies'};
for j = 1:numel(fields)
    field = fields{j};
    if ~isequal(h.config.reference.(field),s.config.reference.(field))
        error('Bicopter:ComparisonProtocol','Reference setting %s differs between the two runs.',field);
    end
end
if h.config.Ts ~= s.config.Ts || ~isequal(h.config.motor,s.config.motor) ...
        || ~isequal(h.config.criteria,s.config.criteria) || ~isequal(h.config.safety,s.config.safety)
    error('Bicopter:ComparisonProtocol','Compare runs with the same sample time, motor and angle limits and tracking criteria.');
end
for method = reshape(methods,1,[])
    hi = find(h.config.methods==method,1);
    si = find(s.config.methods==method,1);
    if ~isequal(h.controllers{hi},s.controllers{si})
        error('Bicopter:ComparisonController','The saved %s controller settings differ between runs.',method);
    end
end
modelled = modelled(ismember(modelled.Method,methods),:);
keys = {'Method','Frequency'};
metrics = {'Reliable','Completed','Fault','SettledFraction','SettlingTime', ...
    'RMSE_deg','SaturationFraction','MissedFraction','TimingErrorFraction', ...
    'VoltageMean','BatteryStable'};
measured = measured(:,[keys {'Repeat'} metrics]);
modelled = modelled(:,[keys metrics]);
measured = renamevars(measured,metrics,strcat('Hardware',metrics));
modelled = renamevars(modelled,metrics,strcat('Simulation',metrics));
measured.HardwareAvailable = true(height(measured),1);
modelled.SimulationAvailable = true(height(modelled),1);
comparison = outerjoin(measured,modelled,'Keys',keys,'MergeKeys',true);
comparison = sortrows(comparison,{'Method','Repeat','Frequency'});
paired = comparison.HardwareAvailable & comparison.SimulationAvailable;
comparison.VoltageDifference_V = comparison.HardwareVoltageMean-comparison.SimulationVoltageMean;
comparison.VoltageComparable = paired & comparison.HardwareBatteryStable ...
    & comparison.SimulationBatteryStable ...
    & abs(comparison.VoltageDifference_V) <= h.config.criteria.maxVoltageSpread;
comparison.Comparable = comparison.VoltageComparable ...
    & comparison.HardwareCompleted & comparison.SimulationCompleted ...
    & comparison.HardwareMissedFraction <= h.config.criteria.maxMissedFraction ...
    & comparison.HardwareTimingErrorFraction <= h.config.criteria.maxTimingError;
comparison.ReliabilityAgrees = comparison.Comparable ...
    & (comparison.HardwareReliable == comparison.SimulationReliable);
comparison.RMSEDifference_deg = comparison.HardwareRMSE_deg-comparison.SimulationRMSE_deg;
folder = fileparts(hardwareFile);
writetable(comparison,fullfile(folder,'simulation_comparison.csv'));
end

function result = compare_latest(c)
% Only reads saved runs; the motors are never started.
for method = c.methods
    file = fullfile(c.output,['latest_hardware_' char(method) '.mat']);
    if ~isfile(file)
        error('Bicopter:MissingRun','No saved %s hardware run in %s. Run hardware_%s first.',method,c.output,lower(method));
    end
end
% Match the two runs with each other, not with the current settings.
saved = load(file,'result').result;
saved.config.output = c.output;
result = hardware_comparison(saved.config,saved.controllers);
if isempty(result)
    error('Bicopter:MismatchedRuns','The latest PID and LQR hardware runs used different settings. Repeat one of them with the settings of the other.');
end
end
