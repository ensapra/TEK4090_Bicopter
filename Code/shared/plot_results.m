function plot_results(r,folder)
% Generate only the two nominal-comparison figures included in the paper.
c = r.config;
methods = c.methods;
summary = r.summary;
summary.WorstTailError = cellfun(@(t) stage_tail_error(t,c),r.trials)';
fig = figure('Visible','off','Position',[100 100 1100 760]);
tiledlayout(fig,2,2);
fields = {'RMSE_deg','SettlingTime','WorstTailError','SettledFraction'};
labels = {'Angle RMSE (deg)','Settling time (s)','Worst tail |angle error| (deg)','Settled transition fraction'};
frequencies = unique(summary.Frequency);
for k = 1:4
    nexttile;
    hold on;
    for method = methods
        rows = summary.Method == method;
        y = summary.(fields{k})(rows);
        f = summary.Frequency(rows);
        errorbar(f,y,zeros(size(y)),zeros(size(y)),'-o','DisplayName',method);
    end
    xlabel('Square-wave cycle frequency (Hz)');
    ylabel(labels{k});
    grid on;
    set(gca,'FontSize',11,'XGrid','off');
    xticks(frequencies);
    xticklabels(compose('%.4g',frequencies));
    xtickangle(0);
    for f = frequencies(:)'
        xline(f,':','Color',[.65 .65 .65],'HandleVisibility','off');
    end
    padding = .05*(max(frequencies)-min(frequencies));
    xlim([min(frequencies)-padding max(frequencies)+padding]);
    if k == 4
        yline(c.criteria.requiredTransitionFraction,'k--', ...
            sprintf('Pass threshold %.0f%%',100*c.criteria.requiredTransitionFraction), ...
            'LabelHorizontalAlignment','left','HandleVisibility','off');
    end
    if k == 3
        tol = rad2deg(c.criteria.tolerance);
        yline(tol,'k--',sprintf('Tolerance %.3g deg',tol),'LabelHorizontalAlignment','left','HandleVisibility','off');
        for method = methods
            row = find(summary.Method == method & ~summary.Reliable,1);
            if ~isempty(row)
                plot(summary.Frequency(row),summary.WorstTailError(row),'kx', ...
                    'MarkerSize',11,'LineWidth',2,'HandleVisibility','off');
            end
        end
        legend('Location','southoutside','Orientation','horizontal');
    else
        legend('Location','best');
    end
end
exportgraphics(fig,fullfile(folder,'comparison_performance.png'),'Resolution',180,'BackgroundColor','white');
close(fig);

fig = figure('Visible','off','Position',[100 100 900 350*numel(methods)]);
tiledlayout(fig,2*numel(methods),2,'TileSpacing','compact','Padding','compact');
for j = 1:numel(methods)
    stages = r.trials(cellfun(@(t) t.method == methods(j),r.trials));
    nexttile(4*j-3,[1 2]);
    hold on;
    times = [];
    references = [];
    angles = [];
    frequencies = [];
    for k = 1:numel(stages)
        t = stages{k};
        d = t.data;
        times = [times;t.sweepStart+d.TrialTime]; %#ok<AGROW>
        references = [references;rad2deg(d.Reference)]; %#ok<AGROW>
        angles = [angles;rad2deg(d.Angle)]; %#ok<AGROW>
        frequencies = [frequencies;t.frequency*ones(height(d),1)]; %#ok<AGROW>
    end
    yyaxis left;
    plot(times,references,'k--','DisplayName','Reference');
    plot(times,angles,'b-','DisplayName','Measured');
    ylabel('Angle (deg)');
    yyaxis right;
    stairs(times,frequencies,'Color',[.8 .3 .2],'DisplayName','Tested frequency');
    ylabel('Cycle frequency (Hz)');
    passing = stages(cellfun(@(t) t.metrics.reliable,stages));
    passText = 'none';
    if ~isempty(passing)
        passText = sprintf('%.3g Hz',passing{end}.frequency);
    end
    last = stages{end};
    title(sprintf('%s continuous sweep: FAIL; last passing %s; failed at stage %d (%.3g Hz)', ...
        methods(j),passText,last.stage,last.frequency));
    xlabel('Sweep time (s)');
    grid on;
    if j == 1
        legend('Location','northoutside','Orientation','horizontal');
    end
    first = max(1,numel(stages)-1);
    for k = first:numel(stages)
        nexttile(4*j-1+k-first);
        plot_transitions(stages{k},c);
    end
end
exportgraphics(fig,fullfile(folder,'comparison_responses.png'),'Resolution',180,'BackgroundColor','white');
close(fig);
end

function plot_transitions(q,c)
t = q.data;
tr = q.metrics.transitions;
hp = 1/(2*q.frequency);
tol = rad2deg(c.criteria.tolerance);
hold on;
extent = 4*tol;
for n = 1:height(tr)
    ix = t.TrialTime >= tr.Start(n)-1e-8 & t.TrialTime < tr.Start(n)+hp-1e-8 & t.Status == 2;
    color = [.2 .45 .75];
    if ~tr.Settled(n)
        color = [.85 .2 .1];
    end
    err = -rad2deg(t.Error(ix)).*sign(t.Reference(ix));
    plot(t.TrialTime(ix)-tr.Start(n),err,'Color',color);
    if ~isempty(err)
        extent = max(extent,1.05*max(abs(err)));
    end
end
yline([-tol tol],'k--');
xline(hp-c.criteria.dwell,'k:');
xlim([0 hp]);
ylim(extent*[-1 1]);
grid on;
xlabel('Time after switch (s)');
ylabel('Angle error (deg)');
title(sprintf('%s at %.3g Hz: %d of %d settled',q.method,q.frequency,sum(tr.Settled),height(tr)));
end

function value = stage_tail_error(q,c)
t = q.data;
tr = q.metrics.transitions;
hp = 1/(2*q.frequency);
values = [];
for n = 1:height(tr)
    a = tr.Start(n);
    b = a+hp;
    ix = find(t.TrialTime >= a-1e-8 & t.TrialTime < b-1e-8 & t.Status == 2);
    if isempty(ix) || t.TrialTime(ix(end)) < b-1.5*c.Ts || any(diff(t.TrialTime(ix)) > 1.5*c.Ts)
        continue;
    end
    deadline = t.TrialTime(ix(end))+c.Ts-c.criteria.dwell;
    first = find(t.TrialTime(ix) <= deadline+1e-8,1,'last');
    if isempty(first) || first >= numel(ix)
        continue;
    end
    values(end+1) = rad2deg(max(abs(t.Error(ix(first:end))))); %#ok<AGROW>
end
value = NaN;
if ~isempty(values)
    value = max(values);
end
end
