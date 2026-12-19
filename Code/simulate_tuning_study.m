function out = simulate_tuning_study(outputDir,trainingPlant)
% Equal-budget reproducible tuning. trainingPlant: 'nominal' or 'rig'.
% 12 joint gain/weight perturbations, 2 train seeds; held seeds and 3 models.
if nargin<1||isempty(outputDir), outputDir=fullfile(tempdir,'bicopter_tuning'); end
if nargin<2, trainingPlant='nominal'; end
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
c=bicopter_config(); [plants,pnames]=plant_variations(c);
switch lower(trainingPlant), case 'nominal', target=1; case 'rig', target=4; otherwise, error('trainingPlant must be nominal or rig'); end
seeds=[11 23]; heldSeeds=[37 53]; heldPlants=[1 3 4];
% Candidate 1 baseline; remaining rows perturb independent parameters.
M=[1 1 1; .7 1 1;1.4 1 1;1 .6 1;1 1.6 1;1 1 .6;1 1 1.6;.7 .7 1.4;1.4 1.4 .7;.7 1.4 .7;1.4 .7 1.4;1.2 .8 1.2];
families=2; % 1 PID and 2 LQR, same M and 12 candidates each.
rows={}; winners=struct();
for f=1:families
 bestWorst=-Inf; bestMean=-Inf; bestTie=Inf;
 for j=1:size(M,1)
  q=perturb(c,f,M(j,:)); scores=zeros(size(seeds)); ties=zeros(size(seeds)); fails=nan(size(seeds)); sat=zeros(size(seeds)); settled=zeros(size(seeds));
  for z=1:numel(seeds)
   w=q; w.seed=seeds(z); w.sim.plants=plants(target); t=simulate_sweep(w,f,1,1,false);
   [scores(z),fails(z),sat(z),settled(z),ties(z)]=summarize(t,w);
  end
  worst=min(scores); avg=mean(scores); tie=mean(ties);
  rows(end+1,:)={trainingPlant,f,j,M(j,1),M(j,2),M(j,3),worst,avg,tie,mean(fails,'omitnan'),mean(settled),mean(sat),false}; %#ok<AGROW>
  if worst>bestWorst || (worst==bestWorst && (avg>bestMean || (avg==bestMean&&tie<bestTie)))
   bestWorst=worst; bestMean=avg; bestTie=tie; winners(f).id=j; winners(f).config=q;
  end
 end
end
for f=1:families, ix=find(cell2mat(rows(:,2))==f & cell2mat(rows(:,3))==winners(f).id); rows{ix,13}=true; end
% Validation: baseline and selected candidate, disjoint seeds and models.
labels={'Baseline PID','Tuned PID','Baseline LQR','Tuned LQR'}; cfg={c,winners(1).config,c,winners(2).config}; meth=[1 1 2 2]; val={};
for k=1:4, for p=heldPlants, for seed=heldSeeds
 q=cfg{k}; q.seed=seed; q.sim.plants=plants(p); t=simulate_sweep(q,meth(k),1,1,false);
 [last,first,sat,settled]=summarize(t,q); val(end+1,:)={labels{k},pnames(p),seed,last,first,settled,sat}; %#ok<AGROW>
end,end,end
% Relax actuator limits only at winning controller's first failed bracket.
relax={};
for f=1:2
 q=winners(f).config; q.seed=heldSeeds(1);
 for p=unique([target 4])
  q.sim.plants=plants(p); t=simulate_sweep(q,f,1,1,false); [~,first]=summarize(t,q);
  if ~isfinite(first), relax(end+1,:)={f,p,NaN,NaN,NaN,"no failed stage"}; continue; end
  ix=find(abs(q.reference.sweepFrequencies-first)<1e-10,1); q.reference.sweepFrequencies=q.reference.sweepFrequencies(ix);
  normal=simulate_sweep(q,f,1,1,false); ideal=simulate_sweep(q,f,1,1,true);
  a=normal{1}.metrics; b=ideal{1}.metrics;
  interpretation="no pass change"; if b.reliable&&~a.reliable, interpretation="clipping implicated"; end
  relax(end+1,:)={f,p,first,a.reliable,b.reliable,interpretation};
 end
end
out.candidates=cell2table(rows,'VariableNames',{'TrainingPlant','Family','Candidate','Mult1','Mult2','Mult3','WorstTrainLastPassHz','MeanTrainLastPassHz','MeanSettlingTie','MeanFirstFailHz','MeanSettledFraction','MeanClippedFraction','Winner'});
out.validation=cell2table(val,'VariableNames',{'Case','Plant','Seed','LastPassHz','FirstFailHz','SettledFraction','ClippedFraction'});
out.relaxed=cell2table(relax,'VariableNames',{'Family','PlantIndex','BracketHz','LimitedPass','RelaxedPass','Interpretation'});
out.seeds=struct('train',seeds,'held',heldSeeds); out.trainingPlant=trainingPlant; out.plantNames=pnames;
if ~isfolder(outputDir), mkdir(outputDir); end
writetable(out.candidates,fullfile(outputDir,'tuning_candidates.csv')); writetable(out.validation,fullfile(outputDir,'tuning_validation.csv')); writetable(out.relaxed,fullfile(outputDir,'tuning_relaxed.csv')); save(fullfile(outputDir,'tuning_study.mat'),'out','winners','M');
disp(out.candidates); disp(out.validation); disp(out.relaxed); fprintf('Saved %s\n',outputDir);
end
function q=perturb(c,f,m)
q=c; if f==1, q.pid.Kp=c.pid.Kp*m(1); q.pid.Ki=c.pid.Ki*m(2); q.pid.Kd=c.pid.Kd*m(3); else, q.lqr.Q=c.lqr.Q*diag(m); end
end
function [last,first,sat,settled,tie]=summarize(t,c)
m=cellfun(@(x)x.metrics,t); i=find([m.reliable],1,'last'); last=0; tie=Inf; if ~isempty(i), last=t{i}.frequency; tie=max(m(i).transitions.SettlingTime); end
first=NaN; if ~m(end).reliable, first=t{end}.frequency; end
sat=max([m.saturationFraction]); settled=m(end).transitionFraction;
end
function diagnostic = simulate_tuning_diagnostics(nominalMat,rigMat,outputCsv)
% Winner-only full-grid PWM diagnostic: 2 targets x 2 families x 2 limits.
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
files={nominalMat,rigMat}; targets=[1 4]; types={'nominal','rig'}; rows={};
for h=1:2
 S=load(files{h},'winners'); [plants,pnames]=plant_variations(bicopter_config());
 for f=1:2
  for p=targets(h)
   c=S.winners(f).config; c.seed=37; c.sim.plants=plants(p); % fresh full-grid config per plant
   for relaxed=[false true]
    t=simulate_sweep(c,f,1,1,relaxed); m=cellfun(@(x)x.metrics,t);
    pass=find([m.reliable],1,'last'); last=NaN; if ~isempty(pass), last=t{pass}.frequency; end
    first=NaN; if ~m(end).reliable, first=t{end}.frequency; end
    clip=max([m.saturationFraction]); if relaxed, clip=NaN; end
    rows(end+1,:)={types{h},f,pnames(p),relaxed,last,first,clip,all([m.completed])}; %#ok<AGROW>
   end
  end
 end
end
diagnostic=cell2table(rows,'VariableNames',{'TrainingTarget','Family','Plant','RelaxedPWM','LastPassHz','FirstFailHz','MaxClippedFraction','Completed'});
writetable(diagnostic,outputCsv); disp(diagnostic);
end
