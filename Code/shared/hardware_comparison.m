function [result,figs] = hardware_comparison(c,bank)
% Compare the latest saved PID and LQR hardware runs. Empty if they do not match.
result = []; figs = gobjects(0);
files = fullfile(c.output,strcat('latest_hardware_',cellstr(c.methods),'.mat'));
[trials,c,bank] = matching_cases(files,c,bank);
if isempty(trials), return; end
[result,figs] = case_results(trials,c,bank,'hardware','hardware_comparison',hardware_folder(c,'hardware_comparison'));
if ~result.batteryComparable
    warning('The hardware cases have unmatched battery voltage. Repeat comparable-charge blocks before ranking controllers.');
end
end
