function C4 = runPartC(P,G,cfg)
tau = P.tau_m; tauD = G.tauD; s = tf('s');
%% PART C
names = {'Attitude PD', 'Altitude PD', 'Altitude PID'};
ctr   = {G.att, G.alt, G.pid};
Ks    = [P.Kphi, P.Ky, P.Ky];

%% C.1
for i = 1:3
    g = ctr{i};  K = Ks(i);
    sys = loopC(g, K, P, tauD);
    Cfb = g.KP + g.KD*s/(tauD*s + 1);
    if g.KI ~= 0, Cfb = Cfb + g.KI/s; end
    L = minreal(K/(s^2*(tau*s + 1))*Cfb, 1e-6);
    [~, PM] = margin(L);
    fprintf('C.1 %s: KP=%.4f KI=%.4f KD=%.4f, stable=%d, PM=%.1f deg\n', ...
            names{i}, g.KP, g.KI, g.KD, all(real(eig(sys.A)) < 0), PM);
    f = figure('Name', ['C1 rlocus ' names{i}]); rlocus(L); hold on;
    pc = pole(feedback(L, 1));
    plot(real(pc), imag(pc), 'ks', 'MarkerFaceColor', 'k');
    title(['C.1 root locus - ' names{i}]);
    saveFig(f, sprintf('C1_rlocus_%d', i), cfg);
    f = figure('Name', ['C1 Bode ' names{i}]); margin(L); grid on;
    title(['C.1 Bode - ' names{i}]);
    saveFig(f, sprintf('C1_bode_%d', i), cfg);
end

%% C.2
t = (0:0.002:15)';
stepSize = [deg2rad(5), 0.5, 0.5];
offs     = [0, 1, 1];
scale    = [180/pi, 1, 1];
ylab     = {'\phi (deg)', 'y (m)', 'y (m)'};
for i = 1:3
    r = stepSize(i)*(t >= 1);
    Y = lsim(loopC(ctr{i}, Ks(i), P, tauD), [r, zeros(size(t))], t);
    [Mp, Ts] = stepMetrics(t, Y(:,1), stepSize(i), 1);
    fprintf('C.2 %s: Mp = %.2f %%, Ts = %.2f s\n', names{i}, Mp, Ts);
    f = figure('Name', ['C2 ' names{i}]);
    plot(t, offs(i)+scale(i)*Y(:,1), t, offs(i)+scale(i)*r, '--'); grid on;
    xlabel('t (s)'); ylabel(ylab{i}); title(['C.2 ' names{i}]);
    legend('response', 'reference', 'Location', 'southeast');
    saveFig(f, sprintf('C2_step_%d', i), cfg);
end

% Required finer-grid verification for one representative linear step.
tFine = (0:0.001:15)';
rFine = 0.5*(tFine >= 1);
Yfine = lsim(loopC(G.pid,P.Ky,P,tauD),[rFine zeros(size(tFine))],tFine);
[mpFine,tsFine] = stepMetrics(tFine,Yfine(:,1),0.5,1);
fprintf('C.2 PID finer grid: Mp = %.2f %%, Ts = %.3f s\n',mpFine,tsFine);

%% C.3
t = (0:0.002:25)';
r = 0.5*(t >= 1);
d = -0.10*P.g*(t >= 8);
Ypd  = lsim(loopC(G.alt, P.Ky, P, tauD), [r d], t);
Ypid = lsim(loopC(G.pid, P.Ky, P, tauD), [r d], t);
after = t >= 8;
e   = r - Ypid(:,1);
dev = max(abs(e(after)));
idx = find(after & abs(e) > 0.02, 1, 'last');
if isempty(idx), rec = 0; else, rec = t(idx) - 8; end
fprintf('C.3 PD offset: predicted %.4f m, simulated %.4f m\n', ...
        0.10*P.g/(P.Ky*G.alt.KP), r(end) - Ypd(end,1));
fprintf('C.3 PID: max deviation %.4f m, recovery %.2f s\n', dev, rec);

pid1 = G.pid;  pid1.b = 1;
tt = (0:0.002:15)';  rr = 0.5*(tt >= 1);
Yb1 = lsim(loopC(pid1,  P.Ky, P, tauD), [rr zeros(size(tt))], tt);
Yb5 = lsim(loopC(G.pid, P.Ky, P, tauD), [rr zeros(size(tt))], tt);
fprintf('C.3 error integral: b=1 %.2e m*s (Mp %.1f %%), b=0.5 %.4f m*s (Mp %.1f %%)\n', ...
        trapz(tt, rr - Yb1(:,1)), stepMetrics(tt, Yb1(:,1), 0.5, 1), ...
        trapz(tt, rr - Yb5(:,1)), stepMetrics(tt, Yb5(:,1), 0.5, 1));

f = figure('Name', 'C3');
subplot(2,1,1);
plot(t, 1+Ypd(:,1), t, 1+Ypid(:,1), t, 1+r, 'k--'); grid on;
ylabel('y (m)'); legend('PD', 'PID (b=0.5)', 'reference', 'Location', 'southeast');
title('C.3 - step at 1 s, force at 8 s');
subplot(2,1,2);
plot(tt, 1+Yb1(:,1), tt, 1+Yb5(:,1), tt, 1+rr, 'k--'); grid on;
xlabel('t (s)'); ylabel('y (m)'); legend('PID b=1', 'PID b=0.5', 'reference', 'Location', 'southeast');
saveFig(f, 'C3_altitude', cfg);

%% C.4
phi0 = deg2rad(10);
GC  = G;  GC.aw = false;
C4  = simulateClassical(P, GC, simOpts(15, cfg.dt, phi0, @(t) [0 1], @(t) [0 0], false, false));
fprintf('C.4: final vx = %.4f m/s, x(end) = %.3f m, min y = %.4f m\n', ...
        C4.vx(end), C4.x(end), min(C4.y));

end
