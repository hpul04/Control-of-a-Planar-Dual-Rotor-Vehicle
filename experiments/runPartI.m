function I = runPartI(P,G,cfg)
% Part I - Two-vehicle load sharing.
%
% I.1: Full nonlinear load-sharing mission.
% I.2: Coordination and mission constraint checks.
% I.3: Pickup with and without altitude integral action.

fprintf('\n========== PART I ==========\n');

%% Nominal state feedback controller

H = stateFeedbackGains(P);

%% Theoretical loaded hover conditions

mLoaded = P.m + P.mL/2;

omegaLoaded = sqrt(mLoaded*P.g/(2*P.kf));

vLoaded = omegaLoaded/P.kv;

fprintf('\n--- Loaded hover conditions ---\n');

fprintf('Nominal vehicle mass: %.6f kg\n', P.m);

fprintf('Total payload mass: %.6f kg\n', P.mL);

fprintf('Payload per vehicle: %.6f kg\n', P.mL/2);

fprintf('Loaded vehicle mass: %.6f kg\n', mLoaded);

fprintf('Nominal hover voltage: %.6f V\n', P.v0);

fprintf('Loaded hover voltage: %.6f V\n', vLoaded);

%% I.1 - Full nonlinear mission

S = simulateLoadSharing( ...
    P,H,G,cfg.dt,'mission',true);

%% Numerical verification with finer time step

Sf = simulateLoadSharing( ...
    P,H,G,cfg.dt/2,'mission',true);

%% I.2 - Mission performance metrics

R = loadSharingMetrics(S,P);

Rf = loadSharingMetrics(Sf,P);

missionTable = struct2table([R; Rf]);

missionTable.Properties.RowNames = ...
    {'NominalStep','FineStep'};

fprintf('\n--- I.1-I.2: Mission metrics ---\n');

disp(missionTable);

%% Constraint checks

fprintf('\n--- Mission constraint checks ---\n');

fprintf('Simulation completed: %d\n', S.complete);

fprintf('Ground contact: %d\n', S.ground);

fprintf('Maximum coordination angle: %.4f deg\n', ...
    R.max_theta_deg);

fprintf('Maximum separation error: %.4f m\n', ...
    R.max_eD);

fprintf('Minimum separation: %.4f m\n', ...
    R.min_separation);

fprintf('Required minimum separation: %.4f m\n', ...
    P.gapMin);

fprintf('Maximum vehicle 1 attitude: %.4f deg\n', ...
    R.max_phi1_deg);

fprintf('Maximum vehicle 2 attitude: %.4f deg\n', ...
    R.max_phi2_deg);

fprintf('Final center x error: %.6f m\n', ...
    R.final_exc);

fprintf('Final center y error: %.6f m\n', ...
    R.final_eyc);

fprintf('Peak applied voltage: %.4f V\n', ...
    R.peak_V);

fprintf('Peak voltage rate: %.4f V/s\n', ...
    R.peak_Vrate);

fprintf('Mission constraints satisfied: %d\n', ...
    R.pass);

fprintf('Fine-step constraints satisfied: %d\n', ...
    Rf.pass);

%% I.1 - Mission position plots

f1 = figure('Name','I1 - Load-sharing mission');

subplot(3,1,1);

plot(S.t,S.vehicle1.x, ...
     S.t,S.vehicle2.x, ...
     S.t,S.vehicle1.xref,'k--', ...
     S.t,S.vehicle2.xref,'k--');

grid on;

ylabel('x (m)');

legend('Vehicle 1','Vehicle 2', ...
       'Vehicle 1 reference','Vehicle 2 reference', ...
       'Location','best');

title('I.1 - Two-vehicle load-sharing mission');

subplot(3,1,2);

plot(S.t,S.vehicle1.y, ...
     S.t,S.vehicle2.y, ...
     S.t,S.ycRef,'k--');

grid on;

ylabel('y (m)');

legend('Vehicle 1','Vehicle 2','Reference', ...
       'Location','best');

subplot(3,1,3);

plot(S.t,S.xc, ...
     S.t,S.xcRef,'k--', ...
     S.t,S.yc, ...
     S.t,S.ycRef,'k:');

grid on;

ylabel('Center position (m)');

xlabel('Time (s)');

legend('x_c','x_{c,ref}', ...
       'y_c','y_{c,ref}', ...
       'Location','best');

saveFig(f1,'I1_load_sharing_mission',cfg);

%% I.2 - Coordination performance

f2 = figure('Name','I2 - Coordination performance');

subplot(4,1,1);

plot(S.t,S.separation,'LineWidth',1.2);

hold on;

yline(P.D,'k--');

yline(P.gapMin,'r--');

grid on;

ylabel('Separation (m)');

legend('Actual separation', ...
       'Desired separation', ...
       'Minimum clearance', ...
       'Location','best');

title('I.2 - Coordination and safety constraints');

subplot(4,1,2);

plot(S.t,S.eD,'LineWidth',1.2);

hold on;

yline(P.sepTol,'r--');

yline(-P.sepTol,'r--');

grid on;

ylabel('e_D (m)');

subplot(4,1,3);

plot(S.t,rad2deg(S.thetaCoord), ...
     'LineWidth',1.2);

hold on;

yline(rad2deg(P.thetaCoordMax),'r--');

yline(-rad2deg(P.thetaCoordMax),'r--');

grid on;

ylabel('\theta_{coord} (deg)');

subplot(4,1,4);

plot(S.t,rad2deg(S.vehicle1.phi), ...
     S.t,rad2deg(S.vehicle2.phi));

hold on;

yline(rad2deg(P.phiMax),'r--');

yline(-rad2deg(P.phiMax),'r--');

grid on;

ylabel('\phi (deg)');

xlabel('Time (s)');

legend('Vehicle 1','Vehicle 2', ...
       'Attitude limits','Location','best');

saveFig(f2,'I2_coordination',cfg);

%% I.2 - Control effort and actuator voltages

f3 = figure('Name','I2 - Actuator performance');

subplot(3,1,1);

plot(S.t,S.vehicle1.v(:,1), ...
     S.t,S.vehicle1.v(:,2), ...
     S.t,S.vehicle1.vcmd(:,1),'--', ...
     S.t,S.vehicle1.vcmd(:,2),'--');

hold on;

yline(P.Vmax,'r:');

grid on;

ylabel('Voltage (V)');

title('Vehicle 1');

legend('v_1','v_2','v_{1,cmd}','v_{2,cmd}', ...
       'Voltage limit','Location','best');

subplot(3,1,2);

plot(S.t,S.vehicle2.v(:,1), ...
     S.t,S.vehicle2.v(:,2), ...
     S.t,S.vehicle2.vcmd(:,1),'--', ...
     S.t,S.vehicle2.vcmd(:,2),'--');

hold on;

yline(P.Vmax,'r:');

grid on;

ylabel('Voltage (V)');

title('Vehicle 2');

legend('v_1','v_2','v_{1,cmd}','v_{2,cmd}', ...
       'Voltage limit','Location','best');

subplot(3,1,3);

Eu1 = cumtrapz(S.t, ...
    sum((S.vehicle1.v-P.v0).^2,2));

Eu2 = cumtrapz(S.t, ...
    sum((S.vehicle2.v-P.v0).^2,2));

plot(S.t,Eu1, ...
     S.t,Eu2, ...
     S.t,Eu1+Eu2,'k--');

grid on;

ylabel('E_u (V^2 s)');

xlabel('Time (s)');

legend('Vehicle 1','Vehicle 2','Total', ...
       'Location','best');

saveFig(f3,'I2_actuator_performance',cfg);

%% I.3 - Pickup-only comparison

SI = simulateLoadSharing( ...
    P,H,G,cfg.dt,'pickup',true);

SNI = simulateLoadSharing( ...
    P,H,G,cfg.dt,'pickup',false);

%% Theoretical steady-state offset without integral action

omegaSumLoaded = 2*(omegaLoaded-P.omega0);

uSumLoaded = 2*(vLoaded-P.v0);

predictedOffset = ...
    (uSumLoaded + H.y.K(3)*omegaSumLoaded) ...
    / H.y.K(1);

%% Pickup metrics

RI = pickupMetrics(SI,P);

RNI = pickupMetrics(SNI,P);

pickupTable = struct2table([RI; RNI]);

pickupTable.Properties.RowNames = ...
    {'WithIntegral','WithoutIntegral'};

fprintf('\n--- I.3: Pickup comparison ---\n');

disp(pickupTable);

fprintf('Theoretical offset without integral: %.6f m\n', ...
    predictedOffset);

fprintf('Simulated offset without integral: %.6f m\n', ...
    RNI.steady_error);

fprintf('Simulated offset with integral: %.6f m\n', ...
    RI.steady_error);

fprintf('Prediction error: %.6e m\n', ...
    abs(predictedOffset-RNI.steady_error));

%% I.3 - Pickup comparison plots

f4 = figure('Name','I3 - Integral action comparison');

subplot(4,1,1);

plot(SI.t,SI.yc, ...
     SNI.t,SNI.yc, ...
     SI.t,SI.ycRef,'k--');

grid on;

ylabel('Altitude (m)');

legend('With integral','Without integral', ...
       'Reference','Location','best');

title('I.3 - Payload pickup comparison');

subplot(4,1,2);

plot(SI.t,SI.mass,'LineWidth',1.2);

grid on;

ylabel('Mass (kg)');

subplot(4,1,3);

plot(SI.t,SI.vehicle1.Iy, ...
     SNI.t,SNI.vehicle1.Iy);

grid on;

ylabel('I_y (V)');

legend('With integral','Without integral', ...
       'Location','best');

subplot(4,1,4);

plot(SI.t,SI.vehicle1.v(:,1), ...
     SNI.t,SNI.vehicle1.v(:,1));

hold on;

yline(vLoaded,'k--');

grid on;

ylabel('Voltage (V)');

xlabel('Time (s)');

legend('With integral','Without integral', ...
       'Loaded hover voltage','Location','best');

saveFig(f4,'I3_pickup_comparison',cfg);

%% Save simulation results

I.mission = S;

I.missionMetrics = R;

I.fineMetrics = Rf;

I.pickupWithIntegral = SI;

I.pickupWithoutIntegral = SNI;

I.pickupMetricsWithIntegral = RI;

I.pickupMetricsWithoutIntegral = RNI;

I.predictedOffset = predictedOffset;

I.loadedMass = mLoaded;

I.loadedHoverVoltage = vLoaded;

save(fullfile(cfg.outDir,'I_results.mat'),'I');

writetable(missionTable, ...
    fullfile(cfg.outDir,'I_mission_metrics.csv'), ...
    'WriteRowNames',true);

writetable(pickupTable, ...
    fullfile(cfg.outDir,'I_pickup_metrics.csv'), ...
    'WriteRowNames',true);

%% Optional animation

%% Optional animation

if cfg.animate

    L = loadSharingLogs(S);

    animator(L,P, ...
        'Title','Part I - Two-Vehicle Load-Sharing Mission', ...
        'Video',fullfile(cfg.outDir,'I_mission.mp4'));

end

end


%% Local function: Mission performance metrics

function R = loadSharingMetrics(S,P)

    t = S.t;

    S1 = S.vehicle1;

    S2 = S.vehicle2;

    V = [S1.v, S2.v];

    VC = [S1.vcmd, S2.vcmd];

    %% Tracking

    R.rms_exc = sqrt(mean(S.exc.^2));

    R.rms_eyc = sqrt(mean(S.eyc.^2));

    R.rms_ex1 = sqrt(mean((S1.xref-S1.x).^2));

    R.rms_ey1 = sqrt(mean((S1.yref-S1.y).^2));

    R.rms_ex2 = sqrt(mean((S2.xref-S2.x).^2));

    R.rms_ey2 = sqrt(mean((S2.yref-S2.y).^2));

    R.final_exc = S.exc(end);

    R.final_eyc = S.eyc(end);

    %% Coordination

    R.max_theta_deg = ...
        max(abs(rad2deg(S.thetaCoord)));

    R.max_eD = max(abs(S.eD));

    R.min_separation = min(S.separation);

    %% Attitude and altitude

    R.max_phi1_deg = max(abs(rad2deg(S1.phi)));

    R.max_phi2_deg = max(abs(rad2deg(S2.phi)));

    R.min_y1 = min(S1.y);

    R.min_y2 = min(S2.y);

    %% Actuator performance

    R.peak_V = max(V(:));

    R.min_V = min(V(:));

    if numel(t) > 1

        dV = diff(V,1,1)./diff(t);

        R.peak_Vrate = max(abs(dV(:)));

    else

        R.peak_Vrate = NaN;

    end

    limited = abs(V-VC) > 1e-9;

    R.lim_frac_11 = mean(limited(:,1));

    R.lim_frac_12 = mean(limited(:,2));

    R.lim_frac_21 = mean(limited(:,3));

    R.lim_frac_22 = mean(limited(:,4));

    %% Control effort

    R.Eu1 = trapz(t,sum((S1.v-P.v0).^2,2));

    R.Eu2 = trapz(t,sum((S2.v-P.v0).^2,2));

    R.EuTotal = R.Eu1 + R.Eu2;

    %% Mission status

    R.ground = S.ground;

    R.complete = S.complete;

    tol = 1e-6;

    R.pass = S.complete ...
        && ~S.ground ...
        && R.max_theta_deg <= rad2deg(P.thetaCoordMax)+tol ...
        && R.max_eD <= P.sepTol+tol ...
        && R.min_separation >= P.gapMin-tol ...
        && R.max_phi1_deg <= rad2deg(P.phiMax)+tol ...
        && R.max_phi2_deg <= rad2deg(P.phiMax)+tol ...
        && abs(R.final_exc) < 0.05 ...
        && abs(R.final_eyc) < 0.05 ...
        && R.min_V >= -tol ...
        && R.peak_V <= P.Vmax+tol ...
        && R.peak_Vrate <= P.Rv+tol;

end


%% Local function: Pickup performance metrics

function R = pickupMetrics(S,P)

    t = S.t;

    S1 = S.vehicle1;

    S2 = S.vehicle2;

    %% Altitude performance

    R.min_altitude = min(S.yc);

    R.max_drop = max(S.ycRef-S.yc);

    % Estimate steady-state error over final 2 seconds.

    idx = t >= t(end)-2;

    R.steady_error = mean(S.eyc(idx));

    %% Control effort

    R.EuTotal = trapz(t, ...
        sum((S1.v-P.v0).^2,2) ...
        + sum((S2.v-P.v0).^2,2));

    %% Voltage

    V = [S1.v, S2.v];

    R.peak_voltage = max(V(:));

    R.final_voltage = mean(V(end,:));

    %% Recovery time after pickup, using 0.02 m band

    R.recovery_time = recoveryTime( ...
        t,S.eyc,5,0.02);

    %% Mission status

    R.ground = S.ground;

    R.complete = S.complete;

end


%% Local function: Recovery time

function Tr = recoveryTime(t,e,t0,band)

    j = find(t >= t0,1,'first');

    if isempty(j)

        Tr = NaN;

        return;

    end

    lastOutside = find( ...
        abs(e(j:end)) > band,1,'last');

    if isempty(lastOutside)

        Tr = 0;

    elseif j+lastOutside <= numel(t)

        Tr = t(j+lastOutside)-t0;

    else

        % The response did not recover during simulation.

        Tr = NaN;

    end

end