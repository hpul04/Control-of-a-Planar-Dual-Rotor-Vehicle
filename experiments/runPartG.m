function runPartG(P, G, cfg)

%% G.1 - Stability margins

s = tf('s');
tau = P.tau_m;
tauD = G.tauD;

% Plant transfer functions
Gy = P.Ky/(s^2*(tau*s + 1));
Gphi = P.Kphi/(s^2*(tau*s + 1));
Gxphi = -P.g/s^2;

% Feedback controllers
Cy = G.pid.KP + G.pid.KI/s ...
     + G.pid.KD*s/(tauD*s + 1);

Cphi = G.att.KP + G.att.KD*s/(tauD*s + 1);

Cx = -(G.gx(1) + G.gx(2)*s/(tauD*s + 1));

% Closed-loop attitude response
Tphi = minreal(Gphi*G.att.KP/(1 + Gphi*Cphi));

% Open-loop systems
Ly = minreal(Gy*Cy);
Lphi = minreal(Gphi*Cphi);
Lx = minreal(Gxphi*Tphi*Cx);

loops = {Ly, Lphi, Lx};
names = {'Altitude', 'Attitude', 'Horizontal'};

for i = 1:3

    L = loops{i};
    M = allmargin(L);

    fprintf('\n--- G.1 %s loop ---\n', names{i});
    fprintf('Closed-loop stable: %d\n', M.Stable);

    disp('Gain margins:');
    disp(table(M.GMFrequency(:), ...
               20*log10(M.GainMargin(:)), ...
        'VariableNames', {'Frequency', 'GM_dB'}));

    disp('Phase margins:');
    disp(table(M.PMFrequency(:), M.PhaseMargin(:), ...
        'VariableNames', {'Crossover', 'PM_deg'}));

    f = figure('Name', ['G.1 ' names{i}]);
    margin(L);
    grid on;
    title(['G.1 - ' names{i} ' loop']);

    saveFig(f, ['G1_' names{i}], cfg);

end

%% G.2 - Parameter robustness

cases = [
    1.0  1.0;
    0.8  0.7;
    0.8  1.3;
    1.2  0.7;
    1.2  1.3
];

caseNames = {
    'Nominal';
    'Light-Fast';
    'Light-Slow';
    'Heavy-Fast';
    'Heavy-Slow'
};

ref = @(t) missionRef(t, P);

dist = @(t) [
     0.15*P.m*P.g*(t >= 10 && t < 11);
    -0.10*P.m*P.g*(t >= 25);
     0
];

o = simOpts(50, cfg.dt, 0, ref, dist, true, true);

S = cell(5,1);

for k = 1:5

    Pact = P;
    Pact.m = cases(k,1)*P.m;
    Pact.tau_m = cases(k,2)*P.tau_m;

    S{k} = simulateClassical(Pact, G, o);

    R = missionMetrics(S{k}, P);

    R.massRatio = cases(k,1);
    R.tauRatio = cases(k,2);
    R.completed = S{k}.t(end) >= 50 && ~S{k}.ground;
    R.groundContact = S{k}.ground;
    R.attitudeViolation = R.max_phi_deg > 25;
    R.finalErrorViolation = ...
        abs(R.final_ex) >= 0.05 || abs(R.final_ey) >= 0.05;

    metrics(k) = R;

end

Results = struct2table(metrics);
Results.Properties.RowNames = caseNames;

fprintf('\n--- G.2 Parameter robustness ---\n');
disp(Results);

writetable(Results, ...
    fullfile(cfg.outDir, 'G2_robustness.csv'), ...
    'WriteRowNames', true);

save(fullfile(cfg.outDir, 'G2_robustness.mat'), ...
    'S', 'Results', 'cases');

f = figure('Name', 'G.2 Parameter robustness');

signals = {'x', 'y', 'phi', 'v'};
labels = {'x (m)', 'y (m)', ...
          'Attitude (deg)', 'Peak motor voltage (V)'};

for j = 1:4

    subplot(4,1,j);
    hold on;
    grid on;

    for k = 1:5

        q = S{k}.(signals{j});

        if j == 3
            q = rad2deg(q);
        elseif j == 4
            q = max(q, [], 2);
        end

        plot(S{k}.t, q);

    end

    ylabel(labels{j});

    if j == 1
        plot(S{1}.t, S{1}.xref, 'k--');
        legend([caseNames; {'Reference'}]);
        title('G.2 - Parameter robustness');
    elseif j == 2
        plot(S{1}.t, S{1}.yref, 'k--');
    elseif j == 3
        yline(25, 'k--');
        yline(-25, 'k--');
    elseif j == 4
        yline(P.Vmax, 'k--');
    end

end

xlabel('Time (s)');
saveFig(f, 'G2_robustness', cfg);

%% G.3 - Time delay analysis

Tdm = zeros(3,1);

for k = 1:3
    [~, PM, ~, wc] = margin(loops{k});
    Tdm(k) = deg2rad(PM)/wc;
end

DelayMargins = table(Tdm, 'RowNames', names);
disp(DelayMargins);

% Combined horizontal-attitude loop at actuator
Lcascade = minreal(Gphi*(Cphi + G.att.KP*Cx*Gxphi));

[~, PMcascade, ~, wccascade] = margin(Lcascade);
TdmCascade = deg2rad(PMcascade)/wccascade;

% Predicted critical delay of the complete vehicle
Tcrit = min(Tdm(1), TdmCascade);

fprintf('Cascade delay margin = %.4f s\n', TdmCascade);
fprintf('Predicted critical delay = %.4f s\n', Tcrit);

delays = [0, 0.05, 0.8*Tcrit, 1.2*Tcrit];
delays = round(delays/cfg.dt)*cfg.dt;

SD = cell(4,1);

for k = 1:4

    o.Td = delays(k);

    SD{k} = simulateClassical(P, G, o);

    RD(k) = missionMetrics(SD{k}, P);

end

DelayResults = struct2table(RD);
DelayResults.Td = delays(:);
DelayResults.GroundContact = cellfun(@(q) q.ground, SD);
DelayResults.Completed = cellfun(@(q) q.t(end)>=50 && ~q.ground, SD);

fprintf('\n--- G.3 Time delay comparison ---\n');
disp(DelayResults);

writetable(DelayResults, ...
    fullfile(cfg.outDir, 'G3_delay_metrics.csv'));

save(fullfile(cfg.outDir, 'G3_delay.mat'), ...
    'SD', 'DelayResults', 'delays');

f = figure('Name', 'G.3 Time delay comparison');

labels = compose('Td = %.3f s', delays);

signals = {'x', 'y', 'phi', 'v'};
yl = {'x (m)', 'y (m)', ...
      'Attitude (deg)', 'Peak motor voltage (V)'};

for j = 1:4

    subplot(4,1,j);
    hold on;
    grid on;

    for k = 1:4

        q = SD{k}.(signals{j});

        if j == 3
            q = rad2deg(q);
        elseif j == 4
            q = max(q, [], 2);
        end

        plot(SD{k}.t, q);

    end

    ylabel(yl{j});

    if j == 1
        legend(labels);
        title('G.3 - Time delay comparison');
    elseif j == 3
        yline(25, 'k--');
        yline(-25, 'k--');
    elseif j == 4
        yline(P.Vmax, 'k--');
    end

end

xlabel('Time (s)');
saveFig(f, 'G3_delay_comparison', cfg);

%% G.4 - Pade approximation

padeLoops = {Ly, Lphi, Lx, Lcascade};

padeNames = {'Altitude', 'Attitude', 'Horizontal', 'Combined cascade'};

for i = 1:4

    L = padeLoops{i};

    [~, PM0, ~, wc] = margin(L);

    for k = 1:4

        Td = delays(k);

        % First-order Pade approximation
        Dp = (1 - Td*s/2)/(1 + Td*s/2);

        Lp = minreal(L*Dp);

        % Exact-delay phase margin
        PMexact(k,1) = PM0 - rad2deg(wc*Td);

        % Pade stability margins
        [GM, PMp] = margin(Lp);

        PMpade(k,1) = PMp;
        GMpade(k,1) = 20*log10(GM);

        stablePade(k,1) = isstable(feedback(Lp,1));

    end

    ResultsPade = table( ...
        delays(:), PMexact, PMpade, ...
        GMpade, PMpade-PMexact, stablePade, ...
        'VariableNames', ...
        {'Td', 'PM_Exact', 'PM_Pade', 'GM_Pade_dB', ...
         'PM_Difference', 'Stable_Pade'});

    fprintf('\n--- G.4 %s loop ---\n', padeNames{i});
    disp(ResultsPade);

end

f = figure('Name', 'G.4 Pade comparison');

for i = 1:4

    [~, PM0, ~, wc] = margin(padeLoops{i});

    td = linspace(0, 1.2*deg2rad(PM0)/wc, 500);

    pmExact = PM0 - rad2deg(wc*td);

    pmPade = PM0 - ...
        rad2deg(2*atan(wc*td/2));

    subplot(2,2,i);

    plot(td, pmExact, 'b', ...
         td, pmPade, 'r--', 'LineWidth', 1.5);

    yline(0, 'k:');
    xline(deg2rad(PM0)/wc, 'b:', 'Exact limit');
    xline(2*tand(PM0/2)/wc, 'r:', 'Pade limit');

    grid on;
    xlabel('Time delay (s)');
    ylabel('Phase margin (deg)');
    title(padeNames{i});
    legend('Exact delay', 'First-order Pade', ...
           'Location', 'best');

end

saveFig(f, 'G4_pade_comparison', cfg);

end