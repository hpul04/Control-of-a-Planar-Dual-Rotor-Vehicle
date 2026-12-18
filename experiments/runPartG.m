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

end