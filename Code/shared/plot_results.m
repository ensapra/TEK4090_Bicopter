function figs = plot_results(input,folder)
% Save plots next to the results.
if ischar(input) || isstring(input)
    loaded = load(input,'result');
    r = loaded.result;
    folder = fileparts(char(input));
else
    r = input;
end
methods = r.config.methods(ismember(r.config.methods,unique(r.summary.Method)));
staged = isfield(r.trials{1},'stage');
selected = select_runs(r,methods,staged);
summary = r.summary;
summary.WorstTailError = NaN(height(summary),1);
if staged
    for k = find(~summary.Unlimited)'
        summary.WorstTailError(k) = stage_tail_error(r.trials{k},r.config);
    end
end
figs(1) = plot_performance(summary,r.config,methods,selected);
[figs(2),trace] = plot_responses(r,methods,selected,staged);
figs(3) = plot_battery(summary,methods,selected);
figs(4) = plot_actuators(trace,r.config.motor);
figureNames = {'performance','responses','battery','actuators'};
export_figures(figs,figureNames,folder,r.label,strcmpi(r.kind,'hardware'));
end

function selected = select_runs(r,methods,staged)
s = r.summary;
freqs = unique(s.Frequency);
middleFrequency = freqs(ceil(numel(freqs)/2));
for j = 1:numel(methods)
    rows = find(s.Method == methods(j) & ~s.Unlimited);
    selected(j) = struct('rows',rows,'example',[],'failure',[]); %#ok<AGROW>
    if isempty(rows), continue; end
    if staged
        hasStage = cellfun(@(q) isfield(q,'stage'),r.trials(rows));
        stageRows = rows(hasStage);
        [~,order] = sort(cellfun(@(q) q.stage,r.trials(stageRows)));
        stageRows = stageRows(order);
        first = rows(1);
        sameRun = s.Repeat(stageRows) == s.Repeat(first) ...
            & s.Scenario(stageRows) == s.Scenario(first);
        selected(j).example = stageRows(sameRun);
        failed = stageRows(~s.Reliable(stageRows));
        selected(j).failure = failed(1:min(1,numel(failed)));
    else
        [~,closest] = min(abs(s.Frequency(rows)-middleFrequency));
        selected(j).example = rows(closest);
    end
end
end

function fig = plot_performance(s,c,methods,selected)
fig = figure('Position',[100 100 1100 760]);
tiledlayout(fig,2,2);
fields = {'RMSE_deg','SettlingTime','WorstTailError','SettledFraction'};
labels = {'Angle RMSE (deg)','Settling time (s)','Worst tail |angle error| (deg)','Settled transition fraction'};
frequencies = unique(s.Frequency(vertcat(selected.rows)));
frequencies = frequencies(isfinite(frequencies));
for k = 1:4
    nexttile;
    hold on;
    for j = 1:numel(methods)
        rows = selected(j).rows;
        fs = unique(s.Frequency(rows));
        y = nan(size(fs)); low = y; high = y;
        for m = 1:numel(fs)
            values = s.(fields{k})(rows(s.Frequency(rows) == fs(m)));
            values=values(isfinite(values));
            if isempty(values), continue; end
            y(m) = mean(values,'omitnan'); low(m)=min(values); high(m)=max(values);
        end
        if any(isfinite(y)), errorbar(fs,y,y-low,high-y,'-o','DisplayName',methods(j)); end
    end
    xlabel('Square-wave cycle frequency (Hz)');
    ylabel(labels{k});
    grid on;
    set(gca,'FontSize',11,'XGrid','off');
    xticks(frequencies);
    xticklabels(compose('%.4g',frequencies));
    xtickangle(0);
    for frequency = frequencies(:)'
        xline(frequency,':','Color',[.65 .65 .65],'HandleVisibility','off');
    end
    if numel(frequencies)>1
        padding = 0.05*(max(frequencies)-min(frequencies));
        xlim([min(frequencies)-padding max(frequencies)+padding]);
    end
    if strcmp(fields{k},'SettledFraction')
        yline(c.criteria.requiredTransitionFraction,'k--', ...
            sprintf('Pass threshold %.0f%%',100*c.criteria.requiredTransitionFraction), ...
            'LabelHorizontalAlignment','left','HandleVisibility','off');
    end
    if strcmp(fields{k},'WorstTailError')
        tolDeg = rad2deg(c.criteria.tolerance);
        yline(tolDeg,'k--',sprintf('Tolerance %.3g deg',tolDeg),'LabelHorizontalAlignment','left','HandleVisibility','off');
        for j=1:numel(methods)
            row = selected(j).failure;
            if ~isempty(row) && isfinite(s.WorstTailError(row))
                plot(s.Frequency(row),s.WorstTailError(row),'kx','MarkerSize',11,'LineWidth',2,'HandleVisibility','off');
            end
        end
        legend('Location','southoutside','Orientation','horizontal');
    else
        legend('Location','best');
    end
end
end

function [fig,t] = plot_responses(r,methods,selected,staged)
fig = figure('Position',[100 100 900 (240+110*staged)*numel(methods)]);
if staged
    tiledlayout(fig,2*numel(methods),2,'TileSpacing','compact','Padding','compact');
    for j = 1:numel(methods)
        nexttile(4*j-3,[1 2]);
        stages = r.trials(selected(j).example);
        if isempty(stages), continue; end
        hold on; ft=[]; fr=[]; fa=[]; ff=[];
        for z=1:numel(stages)
            q=stages{z}; d=q.data; tt=q.sweepStart+d.TrialTime;
            ft=[ft;tt]; fr=[fr;rad2deg(d.Reference)]; fa=[fa;rad2deg(d.Angle)]; ff=[ff;q.frequency*ones(height(d),1)];
        end
        yyaxis left; plot(ft,fr,'k--','DisplayName','Reference'); plot(ft,fa,'b-','DisplayName','Measured'); ylabel('Angle (deg)');
        yyaxis right; stairs(ft,ff,'Color',[.8 .3 .2],'DisplayName','Tested frequency'); ylabel('Cycle frequency (Hz)');
        last=stages{end}; passing=stages(cellfun(@(q) q.metrics.reliable,stages));
        verdict='PASS'; if ~last.metrics.reliable, verdict='FAIL'; end
        if isempty(passing), passText='none'; else, passText=sprintf('%.3g Hz',max(cellfun(@(q) q.frequency,passing))); end
        if last.metrics.reliable
            resultText=sprintf('grid ended at %.3g Hz',last.frequency);
        else
            resultText=sprintf('failed at stage %d (%.3g Hz)',last.stage,last.frequency);
        end
        title(sprintf('%s continuous sweep: %s; last passing %s; %s',methods(j),verdict,passText,resultText));
        xlabel('Sweep time (s)'); grid on;
        if j==1, legend('Location','northoutside','Orientation','horizontal'); end
        for z=max(1,numel(stages)-1):numel(stages)
            nexttile(4*j-1+z-max(1,numel(stages)-1));
            plot_transitions(stages{z},r.config);
        end
        t=last.data;
    end
else
    tiledlayout(fig,numel(methods),1);
    for j = 1:numel(methods)
        nexttile;
        row = selected(j).example;
        if isempty(row), continue; end
        trial = r.trials{row};
        t = trial.data;
        plot(t.TrialTime,rad2deg(t.Reference),'--',t.TrialTime,rad2deg(t.Angle));
        ylabel('Angle (deg)'); title(sprintf('%s, %.3f cycle Hz',methods(j),trial.frequency)); grid on; legend('Reference','Measured');
    end
end
end

function fig = plot_battery(s,methods,selected)
volts = round(s.VoltageMean,4); % Hide rounding noise in the constant simulated supply.
fig = figure;
tiledlayout(fig,2,1);
nexttile;
plot(volts(~s.Unlimited),'o-');
ylabel('Mean battery voltage (V)');
grid on;
nexttile;
hold on;
for j = 1:numel(methods)
    ix = selected(j).rows;
    scatter(volts(ix),s.RMSE_deg(ix),35,'filled','DisplayName',methods(j));
end
xlabel('Mean voltage (V)');
ylabel('Angle RMSE (deg)');
legend('Location','best');
grid on;
end

function fig = plot_actuators(t,motor)
fig = figure;
tiledlayout(fig,2,2);
nexttile;
plot(t.TrialTime,t.RawControl,t.TrialTime,t.AppliedControl);
ylabel('Differential PWM'); xlabel('Time (s)'); legend('Requested','Applied'); grid on;
nexttile;
plot(t.TrialTime,t.PWM_R,t.TrialTime,t.PWM_L);
yline(motor.min,'--'); yline(motor.max,'--');
ylabel('Motor PWM'); xlabel('Time (s)'); legend('Right','Left'); grid on;
nexttile;
plot(t.TrialTime,rad2deg(t.GyroRate));
ylabel('Gyroscope rate (deg/s)'); xlabel('Time (s)'); grid on;
nexttile;
yyaxis left; plot(t.TrialTime,t.Voltage); ylabel('Battery (V)');
yyaxis right; plot(t.TrialTime,100*t.SOC); ylabel('Approximate SOC (%)');
xlabel('Time (s)'); grid on;
end

function export_figures(figs,figureNames,folder,label,isHardware)
% A user may have closed a figure while later plots were being drawn.
valid = isgraphics(figs,'figure');
figs = figs(valid);
figureNames = figureNames(valid);
if isempty(figs), return; end
label = char(label);
for k = 1:numel(figs), figs(k).Name = [label ': ' figureNames{k}]; end
if isHardware
    savefig(figs,fullfile(folder,'plots.fig'));
    images = true(size(figureNames));
else
    savefig(figs,fullfile(folder,[label '_plots.fig']));
    % Export only the simulation images used in the paper.
    images = strcmp(label,'comparison') & ismember(figureNames,{'performance','responses'});
end
for k = find(images)
    file = fullfile(folder,[label '_' figureNames{k} '.png']);
    exportgraphics(figs(k),file,'Resolution',180,'BackgroundColor','white');
end
end

function plot_transitions(q,c)
% Overlay the evaluated transitions as signed error past the new target.
t=q.data; tr=q.metrics.transitions; hp=1/(2*q.frequency); tol=rad2deg(c.criteria.tolerance); hold on;
yExtent=4*tol;
for n=1:height(tr)
    ix=t.TrialTime>=tr.Start(n)-1e-8 & t.TrialTime<tr.Start(n)+hp-1e-8 & t.Status==2;
    color=[.2 .45 .75]; if ~tr.Settled(n), color=[.85 .2 .1]; end
    if any(ix)
        err=-rad2deg(t.Error(ix)).*sign(t.Reference(ix));
        plot(t.TrialTime(ix)-tr.Start(n),err,'Color',color);
        finiteError=err(isfinite(err));
        if ~isempty(finiteError), yExtent=max(yExtent,1.05*max(abs(finiteError))); end
    end
end
yline([-tol tol],'k--'); xline(hp-c.criteria.dwell,'k:');
xlim([0 hp]); ylim(yExtent*[-1 1]); grid on;
xlabel('Time after switch (s)'); ylabel('Angle error (deg)');
title(sprintf('%s at %.3g Hz: %d of %d settled',q.method,q.frequency,sum(tr.Settled),height(tr)));
end
function v = stage_tail_error(q,c)
v=NaN;
if ~isfield(q,'metrics') || ~isfield(q.metrics,'transitions') || ~istable(q.metrics.transitions) || ~istable(q.data), return; end
t=q.data; tr=q.metrics.transitions; hp=1/(2*q.frequency); vals=[];
for n=1:height(tr)
    a=tr.Start(n); b=a+hp;
    ix=find(t.TrialTime>=a-1e-8 & t.TrialTime<b-1e-8 & t.Status==2);
    if isempty(ix) || t.TrialTime(ix(end))<b-1.5*c.Ts || any(diff(t.TrialTime(ix))>1.5*c.Ts), continue; end
    deadline=t.TrialTime(ix(end))+c.Ts-c.criteria.dwell;
    first=find(t.TrialTime(ix)<=deadline+1e-8,1,'last');
    if isempty(first) || first>=numel(ix), continue; end
    tail=ix(first:end);
    if any(~isfinite(t.Error(tail))), continue; end
    vals(end+1)=rad2deg(max(abs(t.Error(tail)))); %#ok<AGROW>
end
if ~isempty(vals), v=max(vals); end
end
