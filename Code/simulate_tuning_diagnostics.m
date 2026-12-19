function diagnostic = simulate_tuning_diagnostics(nominalMat,rigMat,outputCsv)
% Winner-only full-grid PWM diagnostic: 2 targets x 2 families x 2 limits.
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
files={nominalMat,rigMat}; targets=[1 4]; types={'nominal','rig'}; rows={};
for h=1:2
 S=load(files{h},'winners'); [plants,pnames]=plant_variations(bicopter_config());
 for f=1:2
  p=targets(h); c=S.winners(f).config; c.seed=37; c.sim.plants=plants(p);
  for relaxed=[false true]
   t=simulate_sweep(c,f,1,1,relaxed); m=cellfun(@(x)x.metrics,t);
   pass=find([m.reliable],1,'last'); last=NaN; if ~isempty(pass), last=t{pass}.frequency; end
   first=NaN; if ~m(end).reliable, first=t{end}.frequency; end
   clip=max([m.saturationFraction]); if relaxed, clip=NaN; end
   rows(end+1,:)={types{h},f,pnames(p),relaxed,last,first,clip,all([m.completed])}; %#ok<AGROW>
  end
 end
end
diagnostic=cell2table(rows,'VariableNames',{'TrainingTarget','Family','Plant','RelaxedPWM','LastPassHz','FirstFailHz','MaxClippedFraction','Completed'});
writetable(diagnostic,outputCsv); disp(diagnostic);
end
