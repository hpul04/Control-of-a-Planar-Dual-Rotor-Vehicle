function E4 = runPartE(P,G,cfg)

%% E.3
Pst = P;  Pst.Vmax = 1.05*P.v0;
oE3 = simOpts(25, cfg.dt, 0, @(t) [0.5*(t >= 1), 1 + 1.5*(t >= 1)], @(t) [0 0], true, true);
Gaw = G;  Gaw.aw = true;
Gno = G;  Gno.aw = false;
E3a = simulateClassical(Pst, Gaw, oE3);
E3n = simulateClassical(Pst, Gno, oE3);
E3  = {E3a, E3n};  nm = {'with AW', 'without AW'};
for k = 1:2
    S  = E3{k};
    tl = sum(abs(S.v - S.vcmd) > 1e-9, 1)*cfg.dt;
    fprintf('E.3 %s: rotor limited %.2f / %.2f s, max y = %.3f m, max Iy = %.2f V\n', ...
            nm{k}, tl(1), tl(2), max(S.y), max(S.Iy));
end

f = figure('Name', 'E3');
subplot(4,1,1); plot(E3a.t, E3a.y, E3n.t, E3n.y, E3a.t, E3a.yref, 'k--'); grid on;
ylabel('y (m)'); legend('AW', 'no AW', 'y_{ref}', 'Location', 'southeast');
title(sprintf('E.3 stress test, V_{max} = %.2f V', Pst.Vmax));
subplot(4,1,2); plot(E3a.t, E3a.x, E3n.t, E3n.x, E3a.t, E3a.xref, 'k--'); grid on; ylabel('x (m)');
subplot(4,1,3); plot(E3a.t, E3a.Iy, E3n.t, E3n.Iy); grid on; ylabel('I_y (V)');
subplot(4,1,4); hold on; grid on;
plot(E3a.t, E3a.vcmd(:,1), ':', E3a.t, E3a.v(:,1), E3a.t, E3a.v(:,2), '--');
plot([0 25], [Pst.Vmax Pst.Vmax], 'k:');
ylabel('V'); xlabel('t (s)'); legend('v_1^{cmd}', 'v_1', 'v_2', 'V_{max}');
saveFig(f, 'E3_stress', cfg);

%% E.4
missRef = @(t) missionRef(t, P);
missDst = @(t) [0.15*P.m*P.g*(t >= 10 && t < 11), -0.10*P.m*P.g*(t >= 25)];
E4  = simulateClassical(P, G, simOpts(50, cfg.dt,   0, missRef, missDst, true, true));
E4f = simulateClassical(P, G, simOpts(50, cfg.dt/2, 0, missRef, missDst, true, true));
R   = missionMetrics(E4,  P);
Rf  = missionMetrics(E4f, P);
fn  = fieldnames(R);
fprintf('E.4 %-20s %10s %10s\n', 'metric', 'dt', 'dt/2');
for k = 1:numel(fn)
    fprintf('    %-20s %10.4f %10.4f\n', fn{k}, R.(fn{k}), Rf.(fn{k}));
end

f = figure('Name', 'E4');
subplot(4,1,1); plot(E4.t, E4.x, E4.t, E4.xref, 'k--'); grid on;
ylabel('x (m)'); legend('x', 'waypoint', 'Location', 'best'); title('E.4 mission');
subplot(4,1,2); plot(E4.t, E4.y, E4.t, E4.yref, 'k--'); grid on; ylabel('y (m)');
subplot(4,1,3); plot(E4.t, rad2deg(E4.phi), E4.t, rad2deg(E4.phiRef), '--'); grid on;
ylabel('deg'); legend('\phi', '\phi_{ref}');
subplot(4,1,4); plot(E4.t, E4.v(:,1), E4.t, E4.v(:,2), E4.t, E4.vcmd(:,1), ':', E4.t, E4.vcmd(:,2), ':');
grid on; ylabel('V'); xlabel('t (s)'); legend('v_1', 'v_2', 'v_1^{cmd}', 'v_2^{cmd}');
saveFig(f, 'E4_mission', cfg);

save(fullfile(cfg.outDir,'E4_mission.mat'),'E4','E4f','R','Rf');
writetable(struct2table(R), fullfile(cfg.outDir,'E4_metrics.csv'));

%% SIMULINK
if cfg.useSimulink
    mdl = 'dual_rotor_project';
    load_system(fullfile(cfg.root, 'models', [mdl '.slx']));
    [~,     simOut_E3] = runSL(mdl, makeSP(P, Gaw, 2, true, true, 0, Pst.Vmax), 25, cfg.dt);
    [slE4,  simOut_E4] = runSL(mdl, makeSP(P, G,   3, true, true, 0, P.Vmax),   50, cfg.dt);
    Rsl = missionMetrics(slE4, P);
    fprintf('E.4 Simulink: final error x = %.4f m, y = %.4f m, max|phi| = %.2f deg\n', ...
            Rsl.final_ex, Rsl.final_ey, Rsl.max_phi_deg);
    save(fullfile(cfg.outDir, 'animator_input.mat'), 'simOut_E4', 'simOut_E3');
    if cfg.animate, animator(simOut_E4.logsout, P); end
elseif cfg.animate
    animator(classicalLogs(E4),P);
end

end
