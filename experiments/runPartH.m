function runPartH(P, G, cfg)
% Part H - State feedback with integral action.

fprintf('\n========== PART H ==========\n');

%% H.1 / H.2 - Controller design

H = stateFeedbackGains(P);

%% Linear closed-loop systems

% Altitude outputs: y, uSum

Cy = [H.y.Ha;
      -H.y.Ka];

Dy = zeros(2,1);

sysY = ss(H.y.Acl, H.y.Br, Cy, Dy);

% Horizontal outputs: x, phi, uDiff

Cx = [H.x.Ha;
      0 0 1 0 0 0;
      -H.x.Ka];

Dx = zeros(3,1);

sysX = ss(H.x.Acl, H.x.Br, Cx, Dx);

%% H.4(a) - Linear altitude step

fprintf('\n--- H.4(a): Linear altitude step ---\n');

t = (0:0.002:15)';

r = 0.5*(t >= 1);

Ysf = lsim(sysY, r, t);

Ycl = lsim(loopC(G.pid, P.Ky, P, G.tauD), ...
    [r zeros(size(t))], t);

[MpSF, TsSF] = stepMetrics(t, Ysf(:,1), 0.5, 1);

[MpCL, TsCL] = stepMetrics(t, Ycl(:,1), 0.5, 1);

fprintf('State feedback: Mp = %.2f %%, Ts = %.3f s\n', ...
    MpSF, TsSF);

fprintf('Classical PID : Mp = %.2f %%, Ts = %.3f s\n', ...
    MpCL, TsCL);

% Steady-state error over final five seconds

w = t >= 10;

fprintf('State feedback steady-state error: %.6f m\n', ...
    mean(r(w)-Ysf(w,1)));

fprintf('Classical steady-state error: %.6f m\n', ...
    mean(r(w)-Ycl(w,1)));

% Finer linear output grid

tf = (0:0.001:15)';

rf = 0.5*(tf >= 1);

Yfine = lsim(sysY, rf, tf);

[MpFine, TsFine] = stepMetrics(tf, Yfine(:,1), 0.5, 1);

fprintf('State feedback finer grid: Mp = %.2f %%, Ts = %.3f s\n', ...
    MpFine, TsFine);

%% H.4(a) plots

f = figure('Name','H4a Altitude Step');

subplot(2,1,1);

plot(t,1+Ysf(:,1), ...
     t,1+Ycl(:,1), ...
     t,1+r,'k--');

grid on;

ylabel('y (m)');

legend('State feedback','Classical PID','Reference');

title('H.4(a) - Linear altitude step');

subplot(2,1,2);

plot(t,Ysf(:,2),t,Ycl(:,2));

grid on;

xlabel('Time (s)');

ylabel('u_\Sigma (V)');

legend('State feedback','Classical PID');

saveFig(f,'H4a_altitude_step',cfg);

%% H.4(b) - Linear horizontal step

fprintf('\n--- H.4(b): Linear horizontal step ---\n');

t = (0:0.002:20)';

r = P.a*(t >= 1);

Xsf = lsim(sysX, r, t);

sysClassicalX = xloop( ...
    G.gx(1), G.gx(2), G.att, P, G.tauD);

Xcl = lsim(sysClassicalX, r, t);

[MpSF, TsSF] = stepMetrics(t, Xsf(:,1), P.a, 1);

[MpCL, TsCL] = stepMetrics(t, Xcl(:,1), P.a, 1);

fprintf('State feedback: Mp = %.2f %%, Ts = %.3f s\n', ...
    MpSF, TsSF);

fprintf('Classical cascade: Mp = %.2f %%, Ts = %.3f s\n', ...
    MpCL, TsCL);

w = t >= 15;

fprintf('State feedback steady-state error: %.6f m\n', ...
    mean(r(w)-Xsf(w,1)));

fprintf('Classical steady-state error: %.6f m\n', ...
    mean(r(w)-Xcl(w,1)));

%% H.4(b) plots

f = figure('Name','H4b Horizontal Step');

subplot(3,1,1);

plot(t,Xsf(:,1),t,Xcl(:,1),t,r,'k--');

grid on;

ylabel('x (m)');

legend('State feedback','Classical cascade','Reference');

title('H.4(b) - Linear horizontal step');

subplot(3,1,2);

plot(t,rad2deg(Xsf(:,2)), ...
     t,rad2deg(Xcl(:,2)));

grid on;

ylabel('\phi (deg)');

legend('State feedback','Classical cascade');

subplot(3,1,3);

plot(t,Xsf(:,3),t,Xcl(:,4));

grid on;

xlabel('Time (s)');

ylabel('u_\Delta (V)');

saveFig(f,'H4b_horizontal_step',cfg);

%% H.4(c) - Nonlinear altitude and force test

fprintf('\n--- H.4(c): Nonlinear altitude and force test ---\n');

ref = @(t) [0, 1+0.5*(t >= 1)];

dist = @(t) [0, -0.10*P.m*P.g*(t >= 8)];

o = simOpts(25, cfg.dt, 0, ref, dist, false, true);

SF25 = simulateStateFeedback(P, H, G, o);

CL25 = simulateClassical(P, G, o);

printForceMetrics(SF25, P, 'State feedback');

printForceMetrics(CL25, P, 'Classical PID');

%% H.4(c) plots

f = figure('Name','H4c Altitude Force Test');

subplot(3,1,1);

plot(SF25.t,SF25.y, ...
     CL25.t,CL25.y, ...
     SF25.t,SF25.yref,'k--');

grid on;

ylabel('y (m)');

legend('State feedback','Classical PID','Reference');

title('H.4(c) - Disturbance applied at 8 s');

subplot(3,1,2);

plot(SF25.t,SF25.vcmd(:,1),'--', ...
     SF25.t,SF25.v(:,1));

grid on;

ylabel('Voltage (V)');

legend('SF requested','SF applied');

subplot(3,1,3);

plot(SF25.t,SF25.Iy, ...
     CL25.t,CL25.Iy);

grid on;

ylabel('I_y (V)');

xlabel('Time (s)');

legend('State feedback','Classical PID');

saveFig(f,'H4c_altitude_force',cfg);

%% H.5 - Full mission

fprintf('\n--- H.5: Full mission ---\n');

mission = @(t) missionRef(t,P);

dist = @(t) [ ...
    0.15*P.m*P.g*(t >= 10 && t < 11), ...
   -0.10*P.m*P.g*(t >= 25)];

o = simOpts(50, cfg.dt, 0, mission, dist, true, true);

SF = simulateStateFeedback(P, H, G, o);

CL = simulateClassical(P, G, o);

%% Finer-step verification

oFine = o;

oFine.dt = cfg.dt/2;

SFfine = simulateStateFeedback(P, H, G, oFine);

%% Mission performance

RSF = missionMetrics(SF,P);

RCL = missionMetrics(CL,P);

RFine = missionMetrics(SFfine,P);

T = struct2table([RCL; RSF; RFine]);

T.Properties.RowNames = { ...
    'Classical', ...
    'StateFeedback', ...
    'StateFeedbackFine'};

disp(T);

writetable(T, ...
    fullfile(cfg.outDir,'H5_metrics.csv'), ...
    'WriteRowNames',true);

%% Mission constraint checks

fprintf('\nState feedback constraint checks:\n');

fprintf('Ground contact: %d\n', SF.ground);

fprintf('Maximum attitude: %.3f deg\n', RSF.max_phi_deg);

fprintf('Final x error: %.6f m\n', RSF.final_ex);

fprintf('Final y error: %.6f m\n', RSF.final_ey);

fprintf('Peak applied voltage: %.3f V\n', RSF.peak_V);

fprintf('Peak voltage rate: %.3f V/s\n', ...
    max(max(abs(diff(SF.v,1,1))))/cfg.dt);

pass = ~SF.ground ...
    && SF.t(end) >= o.T ...
    && RSF.max_phi_deg <= rad2deg(P.phiMax) ...
    && abs(RSF.final_ex) < 0.05 ...
    && abs(RSF.final_ey) < 0.05 ...
    && all(SF.v(:) >= -1e-9) ...
    && all(SF.v(:) <= P.Vmax+1e-9) ...
    && max(max(abs(diff(SF.v,1,1))))/cfg.dt ...
        <= P.Rv+1e-6;

fprintf('Mission constraints satisfied: %d\n', pass);

%% H.5 mission plots

f = figure('Name','H5 Mission Comparison');

subplot(4,1,1);

plot(SF.t,SF.x, ...
     CL.t,CL.x, ...
     SF.t,SF.xref,'k--');

grid on;

ylabel('x (m)');

legend('State feedback','Classical','Reference');

title('H.5 - Mission comparison');

subplot(4,1,2);

plot(SF.t,SF.y, ...
     CL.t,CL.y, ...
     SF.t,SF.yref,'k--');

grid on;

ylabel('y (m)');

subplot(4,1,3);

plot(SF.t,rad2deg(SF.phi), ...
     CL.t,rad2deg(CL.phi));

hold on;

yline(25,'k--');

yline(-25,'k--');

grid on;

ylabel('\phi (deg)');

legend('State feedback','Classical','Limit');

subplot(4,1,4);

plot(SF.t,SF.v(:,1), ...
     SF.t,SF.v(:,2), ...
     SF.t,SF.vcmd(:,1),':', ...
     SF.t,SF.vcmd(:,2),':');

grid on;

ylabel('Voltage (V)');

xlabel('Time (s)');

legend('v_1','v_2','v_1 cmd','v_2 cmd');

saveFig(f,'H5_mission',cfg);

%% Control effort and limiting comparison

f = figure('Name','H5 Control Comparison');

subplot(2,1,1);

plot(SF.t,SF.v(:,1), ...
     SF.t,SF.v(:,2), ...
     CL.t,CL.v(:,1),'--', ...
     CL.t,CL.v(:,2),'--');

grid on;

ylabel('Voltage (V)');

legend('SF v_1','SF v_2','CL v_1','CL v_2');

subplot(2,1,2);

plot(SF.t,cumtrapz(SF.t,sum((SF.v-P.v0).^2,2)), ...
     CL.t,cumtrapz(CL.t,sum((CL.v-P.v0).^2,2)));

grid on;

xlabel('Time (s)');

ylabel('E_u (V^2 s)');

legend('State feedback','Classical');

saveFig(f,'H5_control_comparison',cfg);

%% Save simulation data

save(fullfile(cfg.outDir,'H5_mission.mat'), ...
    'H','SF','CL','SFfine','RSF','RCL','RFine','T');

%% Additional test - State feedback anti-windup

fprintf('\n--- Part H: Anti-windup stress test ---\n');

%% Reduced voltage limit

Pst = P;

Pst.Vmax = 1.05*P.v0;

%% Stress test scenario

refStress = @(t) [ ...
    0.5*(t >= 1 && t < 12), ...
    1 + 1.5*(t >= 1 && t < 12)];

distStress = @(t) [0 0];

oStress = simOpts(25, cfg.dt, 0, ...
    refStress, distStress, true, true);

%% With anti-windup

Haw = H;

Haw.aw = true;

SAW = simulateStateFeedback(Pst, Haw, G, oStress);

%% Without anti-windup

HnoAW = H;

HnoAW.aw = false;

SNAW = simulateStateFeedback(Pst, HnoAW, G, oStress);

%% Performance comparison

runs = {SAW, SNAW};

names = {'With anti-windup', 'Without anti-windup'};

for k = 1:2

    S = runs{k};

    limitedTime = sum( ...
        abs(S.v(1:end-1,:) - S.vcmd(1:end-1,:)) > 1e-9, ...
        1)*cfg.dt;

    fprintf('\n%s\n', names{k});

    fprintf('Rotor 1 limited time: %.4f s\n', limitedTime(1));

    fprintf('Rotor 2 limited time: %.4f s\n', limitedTime(2));

    fprintf('Maximum |Iy|: %.4f V\n', max(abs(S.Iy)));

    fprintf('Maximum |Ix|: %.4f V\n', max(abs(S.Ix)));

    fprintf('Maximum attitude: %.4f deg\n', ...
        max(abs(rad2deg(S.phi))));

    fprintf('Minimum altitude: %.4f m\n', min(S.y));

    fprintf('Final x error: %.4f m\n', ...
        S.xref(end)-S.x(end));

    fprintf('Final y error: %.4f m\n', ...
        S.yref(end)-S.y(end));

    fprintf('Ground contact: %d\n', S.ground);

    fprintf('Control effort: %.4f V^2 s\n', ...
        trapz(S.t,sum((S.v-P.v0).^2,2)));

    % Recovery after the return command

    outside = S.t >= 12 & ...
        (abs(S.x-S.xref)>0.05 | abs(S.y-S.yref)>0.05);

    idx = find(outside,1,'last');

    if S.ground || S.t(end)<25

        recovery = NaN;

    elseif isempty(idx)

        recovery = 0;

    elseif idx == numel(S.t)

        recovery = NaN;

    else

        recovery = S.t(idx+1)-12;

    end

    fprintf('Return recovery time: %.4f s\n', recovery);

end

%% Plots

f = figure('Name','H Anti-windup Stress Test');

subplot(3,2,1);

plot(SAW.t,SAW.y, ...
     SNAW.t,SNAW.y, ...
     SAW.t,SAW.yref,'k--');

grid on;

ylabel('y (m)');

legend('With AW','Without AW','Reference');

title('Altitude response');

subplot(3,2,2);

plot(SAW.t,SAW.x, ...
     SNAW.t,SNAW.x, ...
     SAW.t,SAW.xref,'k--');

grid on;

ylabel('x (m)');

legend('With AW','Without AW','Reference');

title('Horizontal response');

subplot(3,2,3);

plot(SAW.t,SAW.Iy, ...
     SNAW.t,SNAW.Iy);

grid on;

ylabel('I_y (V)');

legend('With AW','Without AW');

title('Altitude integrator');

subplot(3,2,4);

plot(SAW.t,SAW.Ix, ...
     SNAW.t,SNAW.Ix);

grid on;

ylabel('I_x (V)');

legend('With AW','Without AW');

title('Horizontal integrator');

subplot(3,2,5);

plot(SAW.t,SAW.vcmd(:,1),'--', ...
     SAW.t,SAW.v(:,1));

hold on;

yline(Pst.Vmax,'k:');

grid on;

ylabel('Voltage (V)');

xlabel('Time (s)');

legend('Requested','Applied','Limit');

title('Rotor 1 - With AW');

subplot(3,2,6);

plot(SNAW.t,SNAW.vcmd(:,1),'--', ...
     SNAW.t,SNAW.v(:,1));

hold on;

yline(Pst.Vmax,'k:');

grid on;

ylabel('Voltage (V)');

xlabel('Time (s)');

legend('Requested','Applied','Limit');

title('Rotor 1 - Without AW');

sgtitle('State Feedback Anti-windup Comparison');

saveFig(f,'H_antiwindup_stress',cfg);

save(fullfile(cfg.outDir,'H_antiwindup_stress.mat'), ...
    'SAW','SNAW','Pst');

%% Optional animation

if cfg.animate

    L.x = [SF.t SF.x];

    L.y = [SF.t SF.y];

    L.phi = [SF.t SF.phi];

    L.v1 = [SF.t SF.v(:,1)];

    L.v2 = [SF.t SF.v(:,2)];

    L.v1_cmd = [SF.t SF.vcmd(:,1)];

    L.v2_cmd = [SF.t SF.vcmd(:,2)];

    L.x_ref = [SF.t SF.xref];

    L.y_ref = [SF.t SF.yref];

    L.omega1 = [SF.t SF.omega(:,1)];

    L.omega2 = [SF.t SF.omega(:,2)];

    animator(L,P, ...
    'Title','Part H - State Feedback', ...
    'Video',fullfile(cfg.outDir,'H5_mission.mp4'));

end

end


function printForceMetrics(S, P, name)
% Performance metrics for the 25-second force test.

fprintf('\n%s:\n', name);

e = S.yref-S.y;

after = S.t >= 8;

finalWindow = S.t >= 20;

if any(after)

    fprintf('Maximum deviation after force: %.6f m\n', ...
        max(abs(e(after))));

else

    fprintf('Force test not completed.\n');

end

if S.t(end) >= 25 && any(finalWindow)

    fprintf('Steady-state error: %.6f m\n', ...
        mean(e(finalWindow)));

else

    fprintf('Steady-state error unavailable.\n');

end

idx = find(after & abs(e)>0.02,1,'last');

if S.t(end) < 25

    recovery = NaN;

elseif isempty(idx)

    recovery = 0;

elseif idx == numel(S.t)

    recovery = NaN;

else

    recovery = S.t(idx+1)-8;

end

fprintf('Recovery time: %.4f s\n', recovery);

fprintf('Control effort: %.6f V^2 s\n', ...
    trapz(S.t,sum((S.v-P.v0).^2,2)));

fprintf('Peak voltage: %.4f V\n', max(S.v(:)));

fprintf('Ground contact: %d\n', S.ground);

end