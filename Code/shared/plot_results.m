function figs = plot_results(input,folder)
% Simulation images go next to the results file; hardware images go to Report/figures.
if ischar(input) || isstring(input)
    loaded = load(input,'result');
    r = loaded.result;
    folder = fileparts(char(input));
else
    r = input;
end
methods = r.config.methods(ismember(r.config.methods,unique(r.summary.Method)));
isHardware = strcmpi(r.kind,'hardware');

figs(1) = plot_performance(r,methods);
[figs(2),trace] = plot_responses(r,methods);
figureNames = {'performance','responses'};
if isHardware
    figs(end+1) = plot_battery(r.summary,methods);
    figureNames{end+1} = 'battery';
end
figs(end+1) = plot_actuators(trace,r.config.motor,isHardware);
figureNames{end+1} = 'actuators';
export_figures(figs,figureNames,folder,r.label,methods,isHardware);
end

function fig = plot_performance(r,methods)
s = r.summary;
fig = figure('Name','Controller comparison');
tiledlayout(fig,2,2);
fields = {'RMSE_deg','SettlingTime','WorstTailError','SettledFraction'};
labels = {'Angle RMSE (deg)','Settling time (s)','Worst tail |angle error| (deg)','Settled transition fraction'};
for k = 1:4
    nexttile;
    hold on;
    isTailError = strcmp(fields{k},'WorstTailError');
    for j = 1:numel(methods)
        ix = s.Method == methods(j) & ~s.Unlimited;
        fs = unique(s.Frequency(ix));
        y = nan(size(fs)); low = y; high = y;
        for m = 1:numel(fs)
            if isTailError
                values = stage_tail_errors(r,methods(j),fs(m));
            else
                values = s.(fields{k})(ix & s.Frequency == fs(m));
            end
            values=values(isfinite(values));
            if isempty(values), continue; end
            y(m) = mean(values,'omitnan'); low(m)=min(values); high(m)=max(values);
        end
        if any(isfinite(y)), errorbar(fs,y,y-low,high-y,'-o','DisplayName',methods(j)); end
    end
    xlabel('Square-wave cycle frequency (Hz)');
    ylabel(labels{k});
    grid on;
    if strcmp(fields{k},'SettledFraction')
        yline(r.config.criteria.requiredTransitionFraction,'k--', ...
            sprintf('Pass threshold %.0f%%',100*r.config.criteria.requiredTransitionFraction), ...
            'LabelHorizontalAlignment','left','HandleVisibility','off');
    end
    if isTailError
        tolDeg = rad2deg(r.config.criteria.tolerance);
        yline(tolDeg,'k--',sprintf('Tolerance %.3g deg',tolDeg),'LabelHorizontalAlignment','left','HandleVisibility','off');
        for j=1:numel(methods)
            if isempty(r.trials) || ~isfield(r.trials{1},'stage'), continue; end
            stages=r.trials(cellfun(@(q) isfield(q,'stage') && q.method==methods(j) && ~q.unlimited,r.trials));
            if isempty(stages), continue; end
            [~,ord]=sort(cellfun(@(q) q.stage,stages)); stages=stages(ord);
            fail=find(~cellfun(@(q) q.metrics.reliable,stages),1,'first');
            if ~isempty(fail)
                q=stages{fail}; y=stage_tail_error(q,r.config);
                if isfinite(y), plot(q.frequency,y,'kx','MarkerSize',11,'LineWidth',2,'HandleVisibility','off'); end
            end
        end
        legend('Location','southoutside','Orientation','horizontal');
    else
        legend('Location','best');
    end
end
end

function [fig,t] = plot_responses(r,methods)
s = r.summary;
staged = isfield(r.trials{1},'stage');
fig = figure('Name','Example responses','Position',[100 100 900 (240+110*staged)*numel(methods)]);
if staged
    tiledlayout(fig,2*numel(methods),2,'TileSpacing','compact','Padding','compact');
    for j = 1:numel(methods)
        nexttile(4*j-3,[1 2]);
        ix = find(s.Method == methods(j) & ~s.Unlimited);
        if isempty(ix), continue; end
        rep = s.Repeat(ix(1)); sc = s.Scenario(ix(1));
        stages = r.trials(cellfun(@(q) q.method == methods(j) && q.repeat == rep && q.scenario == sc && ~q.unlimited,r.trials));
        [~,order] = sort(cellfun(@(q) q.stage,stages)); stages = stages(order);
        hold on; ft=[]; fr=[]; fa=[]; ff=[];
        for z=1:numel(stages)
            q=stages{z}; d=q.data; tt=q.sweepStart+d.TrialTime;
            ft=[ft;tt]; fr=[fr;rad2deg(d.Reference)]; fa=[fa;rad2deg(d.Angle)]; ff=[ff;q.frequency*ones(height(d),1)];
        end
        yyaxis left; plot(ft,fr,'k--','DisplayName','Reference'); plot(ft,fa,'b-','DisplayName','Measured'); ylabel('Angle (deg)');
        yyaxis right; stairs(ft,ff,'Color',[.8 .3 .2],'DisplayName','Tested frequency'); ylabel('Cycle frequency (Hz)');
        last=stages{end}; passing=stages(cellfun(@(q) q.metrics.reliable,stages));
        verdict='PASS'; if ~last.metrics.reliable, verdict='FAIL'; end
        if isempty(passing), passText='none'; else, passText=sprintf('%.3f Hz',max(cellfun(@(q) q.frequency,passing))); end
        if last.metrics.reliable
            resultText=sprintf('grid ended at %.3f Hz',last.frequency);
        else
            resultText=sprintf('failed at stage %d (%.3f Hz)',last.stage,last.frequency);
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
    f = r.screen.Frequency(max(1,ceil(height(r.screen)/2)));
    for j = 1:numel(methods)
        ix = find(s.Method == methods(j) & s.Frequency == f & ~s.Unlimited,1);
        nexttile; t = r.trials{ix}.data;
        plot(t.TrialTime,rad2deg(t.Reference),'--',t.TrialTime,rad2deg(t.Angle));
        ylabel('Angle (deg)'); title(sprintf('%s, %.3f cycle Hz',methods(j),f)); grid on; legend('Reference','Measured');
    end
end
end

function fig = plot_battery(s,methods)
fig = figure('Name','Battery and test order');
tiledlayout(fig,2,1);
nexttile;
plot(s.VoltageMean,'o-');
ylabel('Mean battery voltage (V)');
grid on;
nexttile;
hold on;
for j = 1:numel(methods)
    ix = s.Method == methods(j) & ~s.Unlimited;
    scatter(s.VoltageMean(ix),s.RMSE_deg(ix),35,'filled','DisplayName',methods(j));
end
xlabel('Mean voltage (V)');
ylabel('Angle RMSE (deg)');
legend('Location','best');
grid on;
end

function fig = plot_actuators(t,motor,isHardware)
fig = figure('Name','Actuators and sensors');
tiledlayout(fig,2,2);
nexttile;
plot(t.TrialTime,t.RawControl,t.TrialTime,t.AppliedControl);
ylabel('Differential PWM'); xlabel('Time (s)'); legend('Requested','Applied'); grid on;
nexttile;
plot(t.TrialTime,t.PWM_R,t.TrialTime,t.PWM_L);
yline(motor.min,'--'); yline(motor.max,'--');
ylabel('Motor PWM'); xlabel('Time (s)'); legend('Right','Left'); grid on;
if isHardware, nexttile; else, nexttile([1 2]); end
plot(t.TrialTime,rad2deg(t.GyroRate));
ylabel('Gyroscope rate (deg/s)'); xlabel('Time (s)'); grid on;
% The simulated supply is constant, so only hardware has a voltage panel.
if isHardware
    nexttile;
    yyaxis left; plot(t.TrialTime,t.Voltage); ylabel('Battery (V)');
    yyaxis right; plot(t.TrialTime,100*t.SOC); ylabel('Approximate SOC (%)');
    xlabel('Time (s)'); grid on;
end
end

function export_figures(figs,figureNames,folder,label,methods,isHardware)
if isHardware
    savefig(figs,fullfile(folder,'plots.fig'));
    folder = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'Report','figures');
    if numel(methods) == 1, label = ['hardware_' char(methods(1))]; else, label = 'hardware_comparison'; end
else
    label = char(label);
    savefig(figs,fullfile(folder,[label '_plots.fig']));
end
for k = 1:numel(figs)
    file = fullfile(folder,[label '_' figureNames{k} '.png']);
    exportgraphics(figs(k),file,'Resolution',180,'BackgroundColor','white');
    if isHardware, copyfile(file,fullfile(folder,['hardware_' figureNames{k} '.png']),'f'); end
end
end

function plot_transitions(q,c)
% Overlay the evaluated transitions as signed error past the new target.
t=q.data; tr=q.metrics.transitions; hp=1/(2*q.frequency); tol=rad2deg(c.criteria.tolerance); hold on;
for n=1:height(tr)
    ix=t.TrialTime>=tr.Start(n)-1e-8 & t.TrialTime<tr.Start(n)+hp-1e-8 & t.Status==2;
    color=[.2 .45 .75]; if ~tr.Settled(n), color=[.85 .2 .1]; end
    if any(ix), plot(t.TrialTime(ix)-tr.Start(n),-rad2deg(t.Error(ix)).*sign(t.Reference(ix)),'Color',color); end
end
yline([-tol tol],'k--'); xline(hp-c.criteria.dwell,'k:');
xlim([0 hp]); ylim(4*tol*[-1 1]); grid on;
xlabel('Time after switch (s)'); ylabel('Angle error (deg)');
title(sprintf('%s at %.3f Hz: %d of %d settled',q.method,q.frequency,sum(tr.Settled),height(tr)));
end
function values = stage_tail_errors(r,method,freq)
values=[];
if isempty(r.trials) || ~isfield(r.trials{1},'stage'), return; end
stages=r.trials(cellfun(@(q) q.method==method && ~q.unlimited && abs(q.frequency-freq)<1e-10,r.trials));
for n=1:numel(stages)
    v=stage_tail_error(stages{n},r.config);
    if isfinite(v), values(end+1,1)=v; end %#ok<AGROW>
end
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
