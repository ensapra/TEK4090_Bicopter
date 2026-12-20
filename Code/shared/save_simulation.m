function result = save_simulation(trials,c,bank,label)
% Save only this controller's results and plots.
if any(cellfun(@(t) any(t.data.Status(end) == [-5 -8]),trials))
    error('Bicopter:IncompleteSimulation','%s did not run to completion. The previous files in results/simulation were kept.',label);
end
result = publish_simulation(c,@(stage) case_results(trials,c,bank,'simulation',label,stage));
end
