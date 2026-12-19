function out = simulate_operating_case(outputCsv)
% Reproducible simulated operating case; no hardware measurements are added.
% Compares the selected rig-tuned PID/LQR on the fitted author's-rig plant at
% constant 7.4 V and illustrative constant loaded 7.2 V, with independent seed 71.
if nargin < 1 || isempty(outputCsv)
    outputCsv = fullfile(fileparts(mfilename('fullpath')),'results','simulation','operating_case.csv');
end
addpath(fullfile(fileparts(mfilename('fullpath')),'shared'));
c = bicopter_config();
plants = plant_variations(c);
S = load(fullfile(fileparts(mfilename('fullpath')),'results','simulation','tuning_rig.mat'),'winners');
seed = 71;
voltages = [7.4 7.2];
rows = {};
traceTrial = [];
for method = 1:2
    q = S.winners(method).config;
    q.seed = seed;
    q.reference.sweepFrequencies = c.reference.sweepFrequencies;
    q.reference.amplitude = c.reference.amplitude;
    q.reference.cycles = c.reference.cycles;
    q.sim.plants = plants(4); % fitted from original open-loop rig data
    q.sim.voltageEnabled = false;
    for v = voltages
        q.battery.nominal = v; % controller reads same constant voltage; thrust gain uses V/Vnom
        q.battery.start = v; q.battery.end = v;
        trials = simulate_sweep(q,method,1,1,false);
        if method==2 && abs(v-7.4)<1e-8
            ix=find(cellfun(@(x) abs(x.frequency-0.145)<1e-8,trials),1);
            if ~isempty(ix), traceTrial=trials{ix}; end
        end
        m = cellfun(@(x)x.metrics,trials);
        pass = find([m.reliable],1,'last');
        lastHz = NaN; if ~isempty(pass), lastHz = trials{pass}.frequency; end
        failHz = NaN; if ~m(end).reliable, failHz = trials{end}.frequency; end
        for k = 1:numel(trials)
            t=trials{k}; mm=t.metrics;
            rows(end+1,:) = {char(q.methods(method)),seed,v,t.frequency,mm.reliable, ...
                t.stopReason,mm.fault,mm.saturationFraction,mm.transitionFraction, ...
                lastHz,failHz,mm.voltageMean,mm.completed}; %#ok<AGROW>
        end
    end
end
out = cell2table(rows,'VariableNames',{'Controller','Seed','ConstantVoltage_V','Frequency_Hz','Reliable','StopReason','Fault','SaturationFraction','SettledFraction','LastPass_Hz','FirstFail_Hz','MeasuredVoltageMean_V','Completed'});
writetable(out,outputCsv);
if isempty(traceTrial), error('Could not find representative LQR trace at 0.145 Hz'); end
fig=figure('Visible','off','Color','white','Position',[100 100 760 510]);
tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
t=traceTrial.data;
nexttile; plot(t.TrialTime,rad2deg(t.Reference),'k--','LineWidth',1.25); hold on;
plot(t.TrialTime,rad2deg(t.Angle),'Color',[0.05 0.38 0.68],'LineWidth',1.1);
ylabel('Angle (deg)'); legend('Reference','Estimated angle','Location','northeast','Orientation','horizontal'); grid on;
title('Mock data (simulated) - fitted rig model','FontWeight','bold');
nexttile; plot(t.TrialTime,t.PWM_R,'LineWidth',1); hold on; plot(t.TrialTime,t.PWM_L,'LineWidth',1);
yline(c.motor.min,':'); yline(c.motor.max,':'); ylabel('Motor PWM'); legend('Right','Left','Location','northeast','Orientation','horizontal'); grid on;
nexttile; plot(t.TrialTime,t.Voltage,'Color',[0.45 0.25 0.65],'LineWidth',1.25); ylim([7.0 7.8]);
ylabel('Assumed supply (V)'); xlabel('Time (s)'); grid on;
annotation(fig,'textbox',[0.1 0.005 0.8 0.045],'String','MOCK DATA (SIMULATED) | LQR at 0.145 Hz | +/-10 deg reference | constant 7.4 V | seed 71 | not hardware data','EdgeColor','none','HorizontalAlignment','center','FontSize',8);
imagePath=fullfile(fileparts(outputCsv),'operating_case.png');
exportgraphics(fig,imagePath,'Resolution',180,'BackgroundColor','white'); close(fig);
fprintf('Saved %s\n',imagePath);
fprintf('Saved %s\n',outputCsv); disp(out);
end


