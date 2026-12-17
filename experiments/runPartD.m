function D4 = runPartD(P,G,cfg,C4)
tau = P.tau_m; tauD = G.tauD; s = tf('s');
phi0 = deg2rad(10); GC = G; GC.aw = false;
if nargin < 4 || isempty(C4)
    C4 = simulateClassical(P,GC,simOpts(15,cfg.dt,phi0,@(t) [0 1],@(t) [0 0],false,false));
end

%% D.1
K    = P.Kphi;
num  = K*G.att.KP*[tauD 1];
den  = conv([tau 1 0 0], [tauD 1]) + [0 0 0 K*(G.att.KP*tauD + G.att.KD) K*G.att.KP];
Tphi = tf(num, den);
wbIn = bandwidth(Tphi);
Cx = G.gx(1) + G.gx(2)*s/(tauD*s + 1);
Lx = minreal(P.g/s^2*Tphi*Cx, 1e-6);
[~, PMx] = margin(Lx);
fprintf('D.1: inner bandwidth = %.3f rad/s, outer PM = %.1f deg\n', wbIn, PMx);
f = figure('Name', 'D1 rlocus'); rlocus(Lx); hold on;
pc = pole(feedback(Lx, 1));
plot(real(pc), imag(pc), 'ks', 'MarkerFaceColor', 'k');
title('D.1 root locus of G_{x\phi}T_\phi C_x');
saveFig(f, 'D1_rlocus', cfg);
f = figure('Name', 'D1 Bode'); margin(Lx); grid on;
title('D.1 Bode of G_{x\phi}T_\phi C_x');
saveFig(f, 'D1_bode', cfg);

%% D.2 / D.3
t = (0:0.002:20)';
r = P.a*(t >= 1);
Y = cell(1,3);
for i = 1:3
    wn = G.xTun(i,1);  z = G.xTun(i,2);
    sys = xloop(wn^2/P.g, 2*z*wn/P.g, G.att, P, tauD);
    Y{i} = lsim(sys, r, t);
    [Mp, Ts] = stepMetrics(t, Y{i}(:,1), P.a, 1);
    fprintf('D.3 wn=%.2f z=%.2f: Mp = %.2f %%, Ts = %.2f s, bandwidth ratio = %.2f\n', ...
            wn, z, Mp, Ts, wbIn/bandwidth(sys(1,1)));
end

lbl = {'slow (w_n=0.5)', 'selected (w_n=0.7)', 'fast (w_n=1.2)'};
f = figure('Name', 'D3');
subplot(3,1,1); hold on; grid on;
for i = 1:3, plot(t, Y{i}(:,1)); end
plot(t, r, 'k--'); ylabel('x (m)'); legend([lbl {'x_{ref}'}], 'Location', 'southeast');
title('D.3 - horizontal step');
subplot(3,1,2); hold on; grid on;
for i = 1:3, plot(t, rad2deg(Y{i}(:,3)), '--'); end
set(gca, 'ColorOrderIndex', 1);
for i = 1:3, plot(t, rad2deg(Y{i}(:,2))); end
ylabel('deg'); title('\phi_{ref} (dashed) and \phi (solid)');
subplot(3,1,3); hold on; grid on;
for i = 1:3, plot(t, Y{i}(:,4)); end
ylabel('u_\Delta (V)'); xlabel('t (s)');
saveFig(f, 'D3_tunings', cfg);

%% D.4
D4 = simulateClassical(P, GC, simOpts(15, cfg.dt, phi0, @(t) [0 1], @(t) [0 0], true, false));
fprintf('D.4: x(end) = %.4f m (C.4: %.3f m), max|phi| = %.2f deg\n', ...
        D4.x(end), C4.x(end), rad2deg(max(abs(D4.phi))));

f = figure('Name', 'C4 D4');
q  = {C4.x, D4.x; C4.y, D4.y; rad2deg(C4.phi), rad2deg(D4.phi)};
yl = {'x (m)', 'y (m)', '\phi (deg)'};
for k = 1:3
    subplot(3,1,k); plot(C4.t, q{k,1}, D4.t, q{k,2}); grid on; ylabel(yl{k});
    if k == 1
        legend('C.4: no horizontal loop', 'D.4: with horizontal loop', 'Location', 'best');
        title('C.4 / D.4 nonlinear, \phi(0) = 10 deg');
    end
end
xlabel('t (s)');
saveFig(f, 'C4_D4_nonlinear', cfg);

end
