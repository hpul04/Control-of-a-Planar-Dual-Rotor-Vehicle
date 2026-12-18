function runPartF(P, cfg)

s = tf('s');

%% F.1 - Gain-only baseline

Gw = P.Ky / (s * (P.tau_m*s + 1));

PM_des = 60;
ay = 0.05;

% Phase condition
wc0 = tand(90 - PM_des) / P.tau_m;

% Magnitude condition
K0 = wc0 * sqrt(1 + (P.tau_m*wc0)^2) / P.Ky;

% Open-loop and closed-loop systems
Cw0 = K0;
L0 = Cw0 * Gw;
Tw0 = feedback(L0, 1);

% Stability margins
[GM0, PM0, Wpc0, Wgc0] = margin(L0);

% Steady-state error
Kr0 = K0 * P.Ky;
ess_step = 0;
ess_ramp = ay / Kr0;

%% Numerical results

fprintf('\n--- F.1 Gain-only baseline ---\n');
fprintf('K0               = %.6f\n', K0);
fprintf('Crossover        = %.6f rad/s\n', Wgc0);
fprintf('Phase margin     = %.2f deg\n', PM0);
fprintf('Gain margin      = %.2f dB\n', 20*log10(GM0));
fprintf('Kr0              = %.6f\n', Kr0);
fprintf('Step error       = %.6f m/s\n', ess_step);
fprintf('Ramp error       = %.6f m/s\n', ess_ramp);

disp('Closed-loop poles:');
disp(pole(Tw0));

%% Bode plot

f = figure('Name', 'F.1 Gain-only baseline');
margin(L0);
grid on;
title('F.1 - Gain-only vertical-speed loop');

saveFig(f, 'F1_gain_only_bode', cfg);

%% F.2 - Lead-lag synthesis

% Required ramp error constant
Kc = P.cr * K0;

% Gain-only system with increased DC gain
Lc = Kc * Gw;

% Desired crossover frequency
wc = 1 / P.tau_m;

% Lead compensator
phiMax = 25;

Nl = (1 + sind(phiMax)) / ...
    (1 - sind(phiMax));

zl = wc / sqrt(Nl);
pl = Nl * zl;

Flead = Nl * (s + zl) / (s + pl);

% Lag compensator
zg = wc / 10;

M = abs(evalfr(Kc * Gw * Flead, 1i*wc));

beta = sqrt( ...
    (M^2 * (wc^2 + zg^2) - zg^2) / wc^2);

pg = zg / beta;

Flag = (1/beta) * (s + zg) / (s + pg);

% Final lead-lag controller
Cw = Kc * Flead * Flag;

% Open-loop and closed-loop systems
Lw = Cw * Gw;
Tw = feedback(Lw, 1);

% Stability margins
[GMc, PMc, ~, Wgcc] = margin(Lc);
[GMw, PMw, ~, Wgcw] = margin(Lw);

Kr = P.Ky * dcgain(Cw);

%% F.2 Numerical results

fprintf('\n--- F.2 Lead-lag synthesis ---\n');

fprintf('Kc                = %.6f\n', Kc);
fprintf('Nl                = %.6f\n', Nl);
fprintf('Lead zero         = %.6f\n', -zl);
fprintf('Lead pole         = %.6f\n', -pl);
fprintf('Beta              = %.6f\n', beta);
fprintf('Lag zero          = %.6f\n', -zg);
fprintf('Lag pole          = %.6f\n', -pg);

fprintf('\nGain-only with increased Kc:\n');
fprintf('Crossover         = %.6f rad/s\n', Wgcc);
fprintf('Phase margin      = %.2f deg\n', PMc);

fprintf('\nFinal lead-lag design:\n');
fprintf('Crossover         = %.6f rad/s\n', Wgcw);
fprintf('Phase margin      = %.2f deg\n', PMw);
fprintf('Gain margin       = %.2f dB\n', 20*log10(GMw));
fprintf('tau_m * wc        = %.6f\n', P.tau_m*Wgcw);
fprintf('Kr                = %.6f\n', Kr);
fprintf('Kr/Kr0            = %.6f\n', Kr/Kr0);
fprintf('Ramp error        = %.6f m/s\n', ay/Kr);

disp('Closed-loop poles:');
disp(pole(Tw));

disp('All stability margins:');
disp(allmargin(Lw));

%% F.2 Figures

f = figure('Name', 'F.2 Increased gain');
margin(Lc);
grid on;
title('F.2 - Increased gain without compensation');
saveFig(f, 'F2_increased_gain_bode', cfg);

f = figure('Name', 'F.2 Lead-lag design');
margin(Lw);
grid on;
title('F.2 - Final lead-lag compensated loop');
saveFig(f, 'F2_lead_lag_bode', cfg);

%% F.2 Bode comparison with crossover markers

w = logspace(-2, 3, 2000);

systems = {L0, Lc, Lw};

names = {'Baseline K_0', ...
    'Increased K_c', ...
    'Lead-lag compensated'};

wcross = [Wgc0, Wgcc, Wgcw];
PM = [PM0, PMc, PMw];

colors = lines(3);

f = figure('Name', 'F.2 Bode comparison');

% Magnitude plot
subplot(2,1,1);
hold on; grid on;

for k = 1:3
    [mag, ~] = bode(systems{k}, w);

    semilogx(w, 20*log10(squeeze(mag)), ...
        'Color', colors(k,:), ...
        'LineWidth', 1.5, ...
        'DisplayName', names{k});
end

yline(0, 'k--', 'HandleVisibility', 'off');

for k = 1:3

    plot(wcross(k), 0, 'o', ...
        'Color', colors(k,:), ...
        'MarkerFaceColor', colors(k,:), ...
        'HandleVisibility', 'off');

    xline(wcross(k), ':', ...
        sprintf('%.2f rad/s', wcross(k)), ...
        'Color', colors(k,:), ...
        'HandleVisibility', 'off');
end

set(gca, 'XScale', 'log');
xlim([w(1), w(end)]);
ylabel('Magnitude (dB)');
title('F.2 - Open-loop frequency responses');
legend('Location', 'northeast');

% Phase plot
subplot(2,1,2);
hold on; grid on;

for k = 1:3
    [~, phase] = bode(systems{k}, w);

    semilogx(w, squeeze(phase), ...
        'Color', colors(k,:), ...
        'LineWidth', 1.5, ...
        'DisplayName', names{k});
end

yline(-180, 'k--', 'HandleVisibility', 'off');

for k = 1:3

    phaseCross = -180 + PM(k);

    plot(wcross(k), phaseCross, 'o', ...
        'Color', colors(k,:), ...
        'MarkerFaceColor', colors(k,:), ...
        'HandleVisibility', 'off');

    % Phase margin indicator
    plot([wcross(k), wcross(k)], ...
        [-180, phaseCross], '--', ...
        'Color', colors(k,:), ...
        'LineWidth', 1.2, ...
        'HandleVisibility', 'off');

    text(wcross(k)*1.08, phaseCross, ...
        sprintf('PM = %.2f°', PM(k)), ...
        'Color', colors(k,:), ...
        'FontSize', 10);
end

set(gca, 'XScale', 'log');
xlim([w(1), w(end)]);
xlabel('Frequency (rad/s)');
ylabel('Phase (deg)');

saveFig(f, 'F2_bode_comparison', cfg);

%% F.3 - Linear tracking comparison

% Reference-to-control transfer functions
Tu0 = feedback(tf(K0), Gw);
Tu  = feedback(Cw, Gw);

%% F.3.1 - Step reference

tStep = (0:0.001:12)';
Astep = 0.2;

rStep = Astep * ones(size(tStep));

% Vertical-speed responses
wStep0 = lsim(Tw0, rStep, tStep);
wStep  = lsim(Tw,  rStep, tStep);

% Control signals
uStep0 = lsim(Tu0, rStep, tStep);
uStep  = lsim(Tu,  rStep, tStep);

% Step response metrics
info0 = stepinfo(wStep0, tStep, Astep);
info  = stepinfo(wStep,  tStep, Astep);

% Control effort (aggregate perturbation voltage)
Eu0 = trapz(tStep, uStep0.^2);
Eu  = trapz(tStep, uStep.^2);

StepResults = table( ...
    [info0.RiseTime; info.RiseTime], ...
    [info0.SettlingTime; info.SettlingTime], ...
    [info0.Overshoot; info.Overshoot], ...
    [Eu0; Eu], ...
    'VariableNames', ...
    {'RiseTime', 'SettlingTime', ...
     'Overshoot_percent', 'ControlEffort'}, ...
    'RowNames', {'GainOnly', 'LeadLag'});

fprintf('\n--- F.3.1 Step response comparison ---\n');
disp(StepResults);

%% Step response figures

f = figure('Name', 'F.3 Step comparison');

subplot(3,1,1);
plot(tStep, rStep, 'k--', 'LineWidth', 1.2);
hold on;
plot(tStep, wStep0, 'LineWidth', 1.5);
plot(tStep, wStep, 'LineWidth', 1.5);
grid on;
ylabel('Vertical speed (m/s)');
title('F.3 - Speed step tracking');
legend('Reference', 'Gain-only', 'Lead-lag');

subplot(3,1,2);
plot(tStep, rStep-wStep0, 'LineWidth', 1.5);
hold on;
plot(tStep, rStep-wStep, 'LineWidth', 1.5);
grid on;
ylabel('Tracking error (m/s)');
legend('Gain-only', 'Lead-lag');

subplot(3,1,3);
plot(tStep, uStep0, 'LineWidth', 1.5);
hold on;
plot(tStep, uStep, 'LineWidth', 1.5);
grid on;
ylabel('u_\Sigma (V)');
xlabel('Time (s)');
legend('Gain-only', 'Lead-lag');

saveFig(f, 'F3_step_comparison', cfg);

%% F.3.2 - Ramp reference

tRamp = (0:0.001:20)';
rRamp = ay * tRamp;

% Vertical-speed responses
wRamp0 = lsim(Tw0, rRamp, tRamp);
wRamp  = lsim(Tw,  rRamp, tRamp);

% Tracking errors
eRamp0 = rRamp - wRamp0;
eRamp  = rRamp - wRamp;

% Theoretical steady-state errors
ess0 = ay / Kr0;
essLL = ay / Kr;

% Simulated steady-state errors
% Average over the final 2 seconds
idx = tRamp >= tRamp(end)-2;

essSim0 = mean(eRamp0(idx));
essSimLL = mean(eRamp(idx));

RampResults = table( ...
    [Kr0; Kr], ...
    [ess0; essLL], ...
    [essSim0; essSimLL], ...
    'VariableNames', ...
    {'Kr', 'TheoreticalError', 'SimulatedError'}, ...
    'RowNames', {'GainOnly', 'LeadLag'});

fprintf('\n--- F.3.2 Ramp tracking comparison ---\n');
disp(RampResults);

fprintf('Theoretical improvement = %.4f\n', ...
    ess0/essLL);

fprintf('Simulated improvement   = %.4f\n', ...
    essSim0/essSimLL);

%% Ramp response figures

f = figure('Name', 'F.3 Ramp comparison');

subplot(2,1,1);
plot(tRamp, rRamp, 'k--', 'LineWidth', 1.2);
hold on;
plot(tRamp, wRamp0, 'LineWidth', 1.5);
plot(tRamp, wRamp, 'LineWidth', 1.5);
grid on;
ylabel('Vertical speed (m/s)');
title('F.3 - Speed ramp tracking');
legend('Reference', 'Gain-only', 'Lead-lag');

subplot(2,1,2);
plot(tRamp, eRamp0, 'LineWidth', 1.5);
hold on;
plot(tRamp, eRamp, 'LineWidth', 1.5);

yline(ess0, 'b--', 'Theoretical gain-only');
yline(essLL, 'r--', 'Theoretical lead-lag');

grid on;
ylabel('Tracking error (m/s)');
xlabel('Time (s)');
legend('Gain-only', 'Lead-lag', ...
       'Location', 'best');

saveFig(f, 'F3_ramp_comparison', cfg);

%% F.4 - Altitude outer loop

wcOuterTarget = Wgcw / 5;

TwAtTarget = evalfr(Tw, 1i*wcOuterTarget);
kh = wcOuterTarget / abs(TwAtTarget);

LyOut = kh * Tw / s;
Ty = feedback(LyOut, 1);

[GMout, PMout, ~, Wgcout] = margin(LyOut);
Mout = allmargin(LyOut);

fprintf('\n--- F.4 Altitude outer loop ---\n');
fprintf('kh                = %.6f 1/s\n', kh);
fprintf('Outer crossover   = %.6f rad/s\n', Wgcout);
fprintf('Outer PM          = %.2f deg\n', PMout);
fprintf('Inner/outer ratio = %.6f\n', Wgcw/Wgcout);
fprintf('Outer stable      = %d\n', Mout.Stable);

disp('Outer-loop closed-loop poles:');
disp(pole(Ty));

f = figure('Name', 'F.4 Altitude outer loop');
margin(LyOut);
grid on;
title('F.4 - Altitude outer loop');
saveFig(f, 'F4_altitude_outer_loop', cfg);

%% F.5.1 - Nonlinear speed control

G = classicalGains(P);

ref = @(t) [0; 0.2*(t >= 1 && t < 6)];
dist = @(t) zeros(3,1);

o = simOpts(12, 0.001, 0, ref, dist, false, true);

o.verticalMode = 'speed';
o.Cw = Cw;

S = simulateClassical(P, G, o);

fprintf('\n--- F.5.1 Nonlinear speed control ---\n');
fprintf('Final altitude = %.4f m\n', S.y(end));
fprintf('Final speed    = %.6f m/s\n', S.wy(end));
fprintf('Peak voltage   = %.4f V\n', max(S.v(:)));
fprintf('Min voltage    = %.4f V\n', min(S.v(:)));
fprintf('Ground contact = %d\n', S.ground);

f = figure('Name', 'F.5.1 Nonlinear speed control');

subplot(3,1,1);
plot(S.t, S.wref, 'k--', S.t, S.wy, 'b');
grid on;
ylabel('Vertical speed (m/s)');
title('F.5.1 - Nonlinear speed tracking');
legend('Reference', 'Actual');

subplot(3,1,2);
plot(S.t, S.y);
grid on;
ylabel('Altitude (m)');

subplot(3,1,3);
plot(S.t, S.vcmd(:,1), 'k--', S.t, S.v(:,1), 'b');
hold on;
yline(P.Vmax, 'r--');
yline(0, 'r--');
grid on;
ylabel('Motor voltage (V)');
xlabel('Time (s)');
legend('Requested', 'Applied');

saveFig(f, 'F5_nonlinear_speed', cfg);

%% F.5.2 - Nonlinear altitude comparison

ref = @(t) [0; 1 + 0.5*(t >= 1)];
dist = @(t) [0; -0.10*P.m*P.g*(t >= 8); 0];

o = simOpts(25, 0.001, 0, ref, dist, false, true);

% Lead-lag cascade
o.verticalMode = 'cascade';
o.Cw = Cw;
o.kh = kh;
o.wMax = 0.3;

SLL = simulateClassical(P, G, o);

% Part C altitude PID
o.verticalMode = 'PID';

SPID = simulateClassical(P, G, o);

% Tracking errors
eLL = SLL.yref - SLL.y;
ePID = SPID.yref - SPID.y;

% Speed reference before limiter
wrefRaw = kh*eLL;

%% Comparison figure

f = figure('Name', 'F.5 Altitude comparison');

subplot(4,1,1);
plot(SLL.t, SLL.yref, 'k--', ...
     SLL.t, SLL.y, 'b', ...
     SPID.t, SPID.y, 'r');
xline(8, 'k:');
grid on;
ylabel('Altitude (m)');
legend('Reference', 'Cascade', 'PID');

subplot(4,1,2);
plot(SLL.t, eLL, 'b', SPID.t, ePID, 'r');
xline(8, 'k:');
grid on;
ylabel('Error (m)');
legend('Cascade', 'PID');

subplot(4,1,3);
plot(SLL.t, wrefRaw, 'k--', ...
     SLL.t, SLL.wref, 'r', ...
     SLL.t, SLL.wy, 'b');
yline(0.3, 'k:');
yline(-0.3, 'k:');
grid on;
ylabel('Speed (m/s)');
legend('Before limiter', 'After limiter', 'Actual');

subplot(4,1,4);
plot(SLL.t, SLL.v(:,1), 'b', ...
     SPID.t, SPID.v(:,1), 'r');
yline(P.Vmax, 'k--');
yline(0, 'k--');
grid on;
ylabel('Motor voltage (V)');
xlabel('Time (s)');
legend('Cascade', 'PID');

saveFig(f, 'F5_altitude_comparison', cfg);

%% F.5.3 - Performance comparison

Keq = dcgain(Cw)*kh;
essTheory = 0.1*P.g/(P.Ky*Keq);

essLL = mean(eLL(SLL.t >= 23));
essPID = mean(ePID(SPID.t >= 23));

EuLL = trapz(SLL.t, sum((SLL.v-P.v0).^2, 2));
EuPID = trapz(SPID.t, sum((SPID.v-P.v0).^2, 2));

Results = table( ...
    [rms(eLL); rms(ePID)], ...
    [essLL; essPID], ...
    [max(abs(eLL(SLL.t >= 8))); ...
     max(abs(ePID(SPID.t >= 8)))], ...
    [EuLL; EuPID], ...
    [max(SLL.v(:)); max(SPID.v(:))], ...
    'VariableNames', ...
    {'RMSError', 'FinalOffset', 'MaxDisturbanceError', ...
     'ControlEffort', 'PeakVoltage'}, ...
    'RowNames', {'Cascade', 'PID'});

fprintf('\n--- F.5.3 Performance comparison ---\n');
disp(Results);

fprintf('Equivalent gain   = %.6f V/m\n', Keq);
fprintf('Predicted offset  = %.6f m\n', essTheory);
fprintf('Simulated offset  = %.6f m\n', essLL);

end