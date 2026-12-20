function study = simulate_validation_study(c)
% Reproducible checks of fixed gains; this does not reconstruct their tuning history.
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
if nargin == 0
    c = bicopter_config();
end
study.config = c;
study.settings = settings_key(c);
study.matlabVersion = version;
study.controlVersion = ver('control');
study.fineSeeds = 101:110;
study.validationSeeds = 201:205;
study.fineGrid = [c.reference.sweepFrequencies(1:3) 0.0488:0.0005:0.0803];
study.auditFactors = [0.9 1 1.1];
study.validationGeneratorSeed = 14090;
% Verify hypotheses for the lag-free augmented LQR design, not the full loop.
design = c.model;
design.motorTau = [];
[Ap,Bp] = plant_model(design,c.Ts);
A = [Ap zeros(2,1);c.Ts 0 1];
B = [-Bp(:,1);0];
[K,P,poles] = dlqr(A,B,c.lqr.Q,c.lqr.R);
study.controllabilityRank = rank(ctrb(A,B));
study.observabilityRank = rank(obsv(A,sqrt(c.lqr.Q)));
study.designRadius = max(abs(poles));
residual = A'*P*A-P-A'*P*B*((c.lqr.R+B'*P*B)\(B'*P*A))+c.lqr.Q;
study.riccatiResidual = norm(residual,'fro')/max(1,norm(P,'fro'));
assert(study.controllabilityRank == 3 && study.observabilityRank == 3);
assert(study.designRadius < 1 && study.riccatiResidual < 1e-9);

% Audit a finite local neighbourhood on the nominal model and 14 variations.
% These linear, noise-free tests neither use clipping nor select evaluation gains.
training = repmat(c.model,1,15);
changes = [diag([-.2 -.2 -.2]);diag([.2 .2 .2]); ...
    -.2 -.2 -.2;-.2 -.2 .2;-.2 .2 -.2;-.2 .2 .2; ...
    .2 -.2 -.2;.2 -.2 .2;.2 .2 -.2;.2 .2 .2];
for p = 1:size(changes,1)
    training(p+1).dampingRate = c.model.dampingRate*(1+changes(p,1));
    training(p+1).stiffness = c.model.stiffness*(1+changes(p,2));
    training(p+1).angularGain = c.model.angularGain*(1+changes(p,3));
end
study.auditPlants = training;
rows = {};
for method = 1:2
    for i = 1:3
        for j = 1:3
            for k = 1:3
                factors = study.auditFactors([i j k]);
                q = c;
                if method == 1
                    q.pid.Kp = c.pid.Kp*factors(1);
                    q.pid.Ki = c.pid.Ki*factors(2);
                    q.pid.Kd = c.pid.Kd*factors(3);
                    values = [q.pid.Kp q.pid.Ki q.pid.Kd];
                else
                    q.lqr.Q = diag(diag(c.lqr.Q)'.*factors);
                    values = diag(q.lqr.Q)';
                end
                controllers = design_controllers(q);
                settling = NaN(1,numel(training));
                decay = settling;
                overshoot = settling;
                for p = 1:numel(training)
                    [z,angle] = linear_response(q,controllers{method},training(p));
                    decay(p) = -max(real(log(complex(z))/q.Ts));
                    if all(abs(z) < 1)
                        err = angle-q.reference.amplitude;
                        lastOutside = find(abs(err) > q.criteria.tolerance,1,'last');
                        if isempty(lastOutside)
                            settling(p) = 0;
                        elseif lastOutside < numel(angle)
                            settling(p) = lastOutside*q.Ts;
                        end
                        overshoot(p) = max(0,max(err))/(2*q.reference.amplitude)*100;
                    end
                end
                feasible = all(isfinite(settling)) && min(decay) >= .01 && max(overshoot) <= 15;
                rows(end+1,:) = {c.methods(method),values(1),values(2),values(3), ...
                    all(factors == 1),settling(1),max(settling),min(decay),max(overshoot),feasible}; %#ok<AGROW>
            end
        end
    end
    fprintf('Local audit: %s complete\n',c.methods(method));
end
study.audit = cell2table(rows,'VariableNames',{'Method','Value1','Value2','Value3', ...
    'Baseline','NominalSettling','WorstSettling','MinimumDecay','MaximumOvershoot','Feasible'});

% Fine sweeps retain state across every ascending stage and stop at first failure.
rows = {};
stages = {};
for method = 1:2
    q = c;
    q.reference.sweepFrequencies = study.fineGrid;
    for seed = study.fineSeeds
        trials = simulate_sweep(q,method,seed);
        [row,detail] = summarize_sweep(trials,q,method,seed,1);
        rows(end+1,:) = row; %#ok<AGROW>
        stages = [stages;detail]; %#ok<AGROW>
    end
    fprintf('Fine sweep: %s complete\n',c.methods(method));
end
study.fine = cell2table(rows,'VariableNames',summary_names());
study.fineStages = cell2table(stages,'VariableNames',stage_names());
assert(all(isfinite(study.fine.FirstFailHz)),'The fine grid must bracket every failure.');
study.quietFineFail = NaN(1,2);
for method = 1:2
    quiet = c;
    quiet.reference.sweepFrequencies = study.fineGrid;
    quiet.sensor.accelNoise = 0;
    quiet.sensor.gyroNoise = 0;
    trials = simulate_sweep(quiet,method,study.fineSeeds(1));
    assert(~trials{end}.metrics.reliable,'Extend the quiet fine grid.');
    study.quietFineFail(method) = trials{end}.frequency;
end

% Freeze gains and generate joint variations, including lag, after the audit.
% These factors are not used in candidate scoring or controller redesign.
rng(study.validationGeneratorSeed,'twister');
study.validationFactors = .8+.4*rand(8,4); % damping, stiffness, gain, motor lag
study.validationPlants = repmat(c.model,1,8);
rows = {};
stages = {};
for p = 1:8
    model = c.model;
    factors = study.validationFactors(p,:);
    model.dampingRate = model.dampingRate*factors(1);
    model.stiffness = model.stiffness*factors(2);
    model.angularGain = model.angularGain*factors(3);
    model.motorTau = model.motorTau*factors(4);
    study.validationPlants(p) = model;
    q = c;
    q.sim.plants = model;
    for method = 1:2
        for seed = study.validationSeeds
            trials = simulate_sweep(q,method,seed);
            [row,detail] = summarize_sweep(trials,q,method,seed,p);
            rows(end+1,:) = row; %#ok<AGROW>
            stages = [stages;detail]; %#ok<AGROW>
        end
    end
    fprintf('Additional plant %d/8 complete\n',p);
end
study.validation = cell2table(rows,'VariableNames',summary_names());
study.validationStages = cell2table(stages,'VariableNames',stage_names());
assert(all(isfinite(study.validation.FirstFailHz)),'Extend the validation grid.');

% Deliberately induce clipping while checking equivalence through the allocator.
equal = c;
equal.pid.Kp = -K(1);
equal.pid.Ki = -K(3);
equal.pid.Kd = -K(2);
equal.pid.rateTau = 0;
equal.motor.max = 100;
study.clippedEquivalenceGap = 0;
study.clippedEquivalenceSamples = 0;
for seed = 301:303
    pid = simulate_sweep(equal,1,seed);
    lqr = simulate_sweep(equal,2,seed);
    columns = {'Reference','Angle','GyroRate','RawControl','AppliedControl','PWM_R','PWM_L','Saturated'};
    a = cellfun(@(t) t.data{:,columns},pid,'UniformOutput',false);
    a = vertcat(a{:});
    b = cellfun(@(t) t.data{:,columns},lqr,'UniformOutput',false);
    b = vertcat(b{:});
    assert(isequal(size(a),size(b)),'Matched controllers stopped at different samples.');
    study.clippedEquivalenceGap = max(study.clippedEquivalenceGap,max(abs(a-b),[],'all'));
    study.clippedEquivalenceSamples = study.clippedEquivalenceSamples+sum(a(:,end));
end
assert(study.clippedEquivalenceGap < 1e-9 && study.clippedEquivalenceSamples > 0);
study.referencePlants = [c.model reference_plant("secondary")];
publish_simulation(c,@(folder) write_study(folder,study),'validation_*');
end

function [row,detail] = summarize_sweep(trials,c,method,seed,plant)
detail = {};
truePass = false(1,numel(trials));
for k = 1:numel(trials)
    t = trials{k};
    rows = t.data{:,1:11};
    rows(:,4) = t.truth(:,1);
    [~,truth] = trial_data(rows,c,t);
    truePass(k) = truth.reliable;
    use = t.data.TrialTime >= c.reference.warmupCycles/t.frequency-1e-8 & t.data.Status == 2;
    estimatorRMSE = sqrt(mean((t.data.Angle(use)-t.truth(use,1)).^2));
    detail(end+1,:) = {c.methods(method),plant,seed,t.frequency,t.metrics.reliable, ...
        truth.reliable,sum(t.metrics.transitions.Settled),sum(truth.transitions.Settled), ...
        rad2deg(t.metrics.rmse),rad2deg(truth.rmse),rad2deg(estimatorRMSE), ...
        t.metrics.saturationFraction,t.metrics.completed,t.metrics.fault}; %#ok<AGROW>
end
passed = find(cellfun(@(t) t.metrics.reliable,trials),1,'last');
lastPass = NaN;
if ~isempty(passed)
    lastPass = trials{passed}.frequency;
end
firstFail = NaN;
if ~trials{end}.metrics.reliable
    firstFail = trials{end}.frequency;
end
lastTruth = find(cumprod(double(truePass)),1,'last');
truthLast = NaN;
if ~isempty(lastTruth)
    truthLast = trials{lastTruth}.frequency;
end
firstTruth = find(~truePass,1);
truthFail = NaN;
if ~isempty(firstTruth)
    truthFail = trials{firstTruth}.frequency;
end
row = {c.methods(method),plant,seed,lastPass,firstFail,truthLast,truthFail};
end

function names = summary_names()
names = {'Method','Plant','Seed','LastPassHz','FirstFailHz','TrueLastPassHz','TrueFirstFailHz'};
end

function names = stage_names()
names = {'Method','Plant','Seed','Frequency','Pass','TruePass','Settled','TrueSettled', ...
    'RMSE','TrueRMSE','EstimatorRMSE','ClippedFraction','Completed','Fault'};
end

function ok = write_study(folder,study)
writetable(study.audit,fullfile(folder,'validation_gain_audit.csv'));
writetable(study.fine,fullfile(folder,'validation_fine_summary.csv'));
writetable(study.fineStages,fullfile(folder,'validation_fine_stages.csv'));
writetable(study.validation,fullfile(folder,'validation_plant_summary.csv'));
writetable(study.validationStages,fullfile(folder,'validation_plant_stages.csv'));
factors = array2table(study.validationFactors,'VariableNames',{'Damping','Stiffness','Gain','MotorLag'});
writetable(factors,fullfile(folder,'validation_plant_factors.csv'));

fid = fopen(fullfile(folder,'validation_config.json'),'w');
cleanup = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',jsonencode(struct('config',study.config,'fineGrid',study.fineGrid, ...
    'fineSeeds',study.fineSeeds,'validationSeeds',study.validationSeeds, ...
    'generatorSeed',study.validationGeneratorSeed,'matlabVersion',study.matlabVersion),PrettyPrint=true));
clear cleanup
write_numbers(fullfile(folder,'validation_numbers.tex'),'valid',paper_numbers(study));
plot_validation(study,folder);
ok = true;
end

function v = paper_numbers(s)
v.Settings = s.settings;
v.ControllabilityRank = sprintf('%d',s.controllabilityRank);
v.DesignRadius = sprintf('%.6f',s.designRadius);
v.RiccatiResidual = sprintf('%.2g',s.riccatiResidual);
v.EquivalenceGap = sprintf('%.2g',s.clippedEquivalenceGap);
v.ClippedSamples = sprintf('%d',s.clippedEquivalenceSamples);
v.EstimatorMaxRMSE = sprintf('%.3f',max(s.fineStages.EstimatorRMSE));
v.FineDisagreements = sprintf('%d',sum(s.fineStages.Pass ~= s.fineStages.TruePass));
v.FineStages = sprintf('%d',height(s.fineStages));
for method = 1:2
    label = char(s.config.methods(method));
    label = [label(1) lower(label(2:end))];
    fine = s.fine(s.fine.Method == s.config.methods(method),:);
    extra = s.validation(s.validation.Method == s.config.methods(method),:);
    v.([label 'FinePass']) = span(fine.LastPassHz);
    v.([label 'FineFail']) = span(fine.FirstFailHz);
    v.([label 'FineQuietFail']) = sprintf('%.4g',s.quietFineFail(method));
    v.([label 'ValidationFail']) = span(extra.FirstFailHz);
    audit = s.audit(s.audit.Method == s.config.methods(method),:);
    baseline = audit(audit.Baseline,:);
    v.([label 'AuditNominal']) = sprintf('%.2f',baseline.NominalSettling);
    v.([label 'AuditWorst']) = sprintf('%.2f',baseline.WorstSettling);
    v.([label 'AuditFeasible']) = sprintf('%d',sum(audit.Feasible));
    feasible = audit(audit.Feasible,:);
    if isempty(feasible)
        v.([label 'AuditBest']) = 'none';
    else
        v.([label 'AuditBest']) = sprintf('%.2f',min(feasible.WorstSettling));
    end
end
plantPrefixes = {'PlantOne','PlantTwo'};
for p = 1:2
    model = s.referencePlants(p);
    prefix = plantPrefixes{p};
    v.([prefix 'Damping']) = sprintf('%.5g',model.dampingRate);
    v.([prefix 'Stiffness']) = sprintf('%.5g',model.stiffness);
    v.([prefix 'Gain']) = sprintf('%.5g',model.angularGain);
    if isempty(model.motorTau)
        v.([prefix 'Lag']) = 'none';
    else
        v.([prefix 'Lag']) = sprintf('%.5g',model.motorTau);
    end
end
paired = unstack(s.validation(:,{'Plant','Seed','Method','FirstFailHz'}),'FirstFailHz','Method');
v.ValidationPidEarlier = sprintf('%d',sum(paired.PID < paired.LQR));
v.ValidationLqrEarlier = sprintf('%d',sum(paired.LQR < paired.PID));
v.ValidationTies = sprintf('%d',sum(paired.PID == paired.LQR));
end

function out = span(x)
assert(all(isfinite(x)),'A quoted bracket endpoint is missing.');
out = sprintf('%.4g',min(x));
if max(x)-min(x) > 1e-10
    out = sprintf('%.4g--%.4g',min(x),max(x));
end
end

function plot_validation(study,folder)
fig = figure('Visible','off','Position',[100 100 900 310]);
cleanup = onCleanup(@() close(fig));
tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
colors = [0 .447 .741;.85 .325 .098];
nexttile;
hold on;
for method = 1:2
    t = study.fine(study.fine.Method == study.config.methods(method),:);
    for seed = 1:height(t)
        h = plot([t.LastPassHz(seed) t.FirstFailHz(seed)], ...
            seed+[0 0]+(method-1)*.15,'-o','Color',colors(method,:), ...
            'MarkerSize',3,'DisplayName',study.config.methods(method));
        if seed > 1
            h.HandleVisibility = 'off';
        end
    end
end
xlabel('Last passing to first failing frequency (Hz)');
ylabel('Noise-seed index');
title('Refined nominal sweep');
grid on;
legend('Location','best');
nexttile;
hold on;
for method = 1:2
    t = study.validation(study.validation.Method == study.config.methods(method),:);
    for p = 1:8
        f = t.FirstFailHz(t.Plant == p);
        h = plot(p+(method-1.5)*.24+linspace(-.06,.06,numel(f))',f,'o', ...
            'Color',colors(method,:),'MarkerSize',4,'DisplayName',study.config.methods(method));
        if p > 1
            h.HandleVisibility = 'off';
        end
    end
end
xlabel('Additional plant');
ylabel('First failing frequency (Hz)');
title('Fixed gains, joint parameter variation');
grid on;
xticks(1:8);
legend('Location','best');
exportgraphics(fig,fullfile(folder,'validation_study.png'),'Resolution',220,'BackgroundColor','white');
end
