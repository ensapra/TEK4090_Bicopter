function figs = plot_results(input)
if ischar(input) || isstring(input), loaded = load(input,'result'); r = loaded.result; else, r = input; end
s = r.summary;
methods = r.config.methods(ismember(r.config.methods,unique(s.Method)));
figs(1) = figure('Name','Controller comparison');
tiledlayout(2,2);
fields = {'RMSE_deg','SettlingTime','SaturationFraction','SettledFraction'};
labels = {'Angle RMSE (deg)','Settling time (s)','Fraction at PWM limit','Settled transition fraction'};
for k = 1:4
    nexttile;
    hold on;
    for j = 1:numel(methods)
        ix = s.Method == methods(j) & ~s.Unlimited;
        fs = unique(s.Frequency(ix));
        y = zeros(size(fs));
        low = y;
        high = y;
        for m = 1:numel(fs)
            values = s.(fields{k})(ix & s.Frequency == fs(m));
            y(m) = mean(values,'omitnan');
            low(m) = min(values,[],'omitnan');
            high(m) = max(values,[],'omitnan');
        end
        errorbar(fs,y,y-low,high-y,'-o','DisplayName',methods(j));
    end
    xlabel('Square-wave cycle frequency (Hz)');
    ylabel(labels{k});
    grid on;
    legend('Location','best');
end
figs(2) = figure('Name','Example responses');
set(figs(2),'Position',[100 100 900 240*numel(methods)]);
tiledlayout(numel(methods),1);
f = r.screen.Frequency(max(1,ceil(height(r.screen)/2)));
for j = 1:numel(methods)
    ix = find(s.Method == methods(j) & s.Frequency == f & ~s.Unlimited,1);
    nexttile;
    t = r.trials{ix}.data;
    plot(t.TrialTime,rad2deg(t.Reference),'--',t.TrialTime,rad2deg(t.Angle));
    ylabel('Angle (deg)');
    title(sprintf('%s, %.3f cycle Hz',methods(j),f));
    if any(t.Status < 0), title(sprintf('%s, %.3f cycle Hz, stopped (status %g)',methods(j),f,t.Status(end))); end
    grid on;
    legend('Reference','Measured');
end
xlabel('Time (s)');
figs(3) = figure('Name','Battery and test order');
tiledlayout(2,1);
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
figs(4) = figure('Name','Actuators and sensors');
tiledlayout(2,2);
nexttile;
plot(t.TrialTime,t.RawControl,t.TrialTime,t.AppliedControl);
ylabel('Differential PWM'); xlabel('Time (s)'); legend('Requested','Applied'); grid on;
nexttile;
plot(t.TrialTime,t.PWM_R,t.TrialTime,t.PWM_L);
yline(r.config.motor.min,'--'); yline(r.config.motor.max,'--');
ylabel('Motor PWM'); xlabel('Time (s)'); legend('Right','Left'); grid on;
nexttile;
plot(t.TrialTime,rad2deg(t.GyroRate));
ylabel('Gyroscope rate (deg/s)'); xlabel('Time (s)'); grid on;
nexttile;
yyaxis left; plot(t.TrialTime,t.Voltage); ylabel('Battery (V)');
yyaxis right; plot(t.TrialTime,100*t.SOC); ylabel('Approximate SOC (%)');
xlabel('Time (s)'); grid on;
if isfield(r,'folder') && isfolder(r.folder)
    savefig(figs,fullfile(r.folder,'plots.fig'));
end
folder = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'Report','figures');
if ~isfolder(folder), mkdir(folder); end
label = char(r.kind);
if numel(methods) == 1, label = [label '_' char(methods(1))]; else, label = [label '_comparison']; end
names = {'performance','responses','battery','actuators'};
for k = 1:numel(figs)
    file = fullfile(folder,[label '_' names{k} '.png']);
    exportgraphics(figs(k),file,'Resolution',180,'BackgroundColor','white');
    copyfile(file,fullfile(folder,[char(r.kind) '_' names{k} '.png']),'f');
end
fprintf('Updated report figures: %s\n',folder);
end
