function runPartA(P, cfg)
% Part A: open-loop plant experiments.
z0 = [0,0,1,0,0,0,P.omega0,P.omega0]; % Equilibrium points (hover) for Nonlinear Model
z0_delta = zeros(size(z0)); % Initial values (zero deviations) for linear model

% ode function options
opt_nl  = odeset('RelTol', 1e-8, 'AbsTol', 1e-10, 'MaxStep', 0.005, 'Events', @groundEvent);
opt_lin = odeset('RelTol', 1e-8, 'AbsTol', 1e-10, 'MaxStep', 0.005);


%% Hover Test Part A - 2
tspan = [0, 5];

options = opt_nl;

[t, Z, te, ze] = ode45(@(t, z) NonlinearModel(z, P.v0, P.v0, 0, 0, 0, P), tspan, z0, options); % Output is the z(t) state matrix.
Z_dot = zeros(size(Z'));

if ~isempty(te)
    fprintf('Ground contact (y <= 0)! t = %.4f s, x = %.4f m\n', te(1), ze(1, 1));
end

for k = 1:length(t)
    Z_dot(:,k) = NonlinearModel(Z(k,:), P.v0, P.v0, 0, 0, 0, P); % state derivatives
end

fprintf('A.2 maximum state derivative: %.3e\n', max(abs(Z_dot), [], "all"));

%% Common Voltage Test Part A - 3

tspanA = 0:0.002:1;
dv_common = 0.2; % common voltage change value

% Test A common voltage change
dv1 = @(t) dv_common;
dv2 = @(t) dv_common;

% Predicted y accelleration
y_ddot_pred = P.Ky * (2 * dv_common);

[t_nl, Z_nl, teA] = ode45(@(t, z) NonlinearModel(z, P.v0 + dv1(t), P.v0 + dv2(t), 0, 0, 0, P), tspanA, z0,opt_nl); % Output is the z(t) state matrix.

[t_lin, d_Z_lin] = ode45(@(t, dz) dualRotorLinearModel(dz, dv1(t), dv2(t), 0, 0, 0, P), tspanA, z0_delta,opt_lin); % Output is the z(t) state matrix.

if ~isempty(teA)
    fprintf('Test A ground contact: t = %.4f s\n', teA(1));
end

Z_lin = d_Z_lin + z0; % state values from linear model

Z_dot_nl = zeros(size(Z_nl'));
Z_dot_lin = zeros(size(d_Z_lin'));

for k = 1:length(t_nl)
    Z_dot_nl(:,k) = NonlinearModel(Z_nl(k,:), P.v0 + dv1(t_nl(k)), P.v0 + dv2(t_nl(k)), 0, 0, 0, P);
end

for k = 1:length(t_lin)
    Z_dot_lin(:,k) = dualRotorLinearModel(d_Z_lin(k,:), dv1(t_lin(k)), dv2(t_lin(k)), 0, 0, 0, P);
end

% Graphs
fA3a = figure('Name', 'Common Voltage Change');
subplot(2,1,1);
plot(t_nl, Z_dot_nl(4, :), 'b', 'LineWidth', 1.5); hold on;
plot(t_lin, Z_dot_lin(4, :), 'r--', 'LineWidth', 1.5);
yline(y_ddot_pred, 'k:', 'LineWidth', 1.2);
xline(P.tau_m, 'g--', 'LineWidth', 1.2);
ylabel('$\ddot{y}$ (m/s$^2$)', 'Interpreter', 'latex');
legend('Nonlinear', 'Linear', 'Predicted Constant Accel', '\tau_m', 'Location', 'best');
title('Vertical Accel');

subplot(2,1,2);
plot(t_nl, Z_nl(:, 3), 'b', 'LineWidth', 1.5); hold on;
plot(t_lin, Z_lin(:, 3), 'r--', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('y (m)');
legend('Nonlinear', 'Linear', 'Location', 'best');
title('Altitude Response');
grid on;

%% Differential Change Part A - 3

dv_diff = 0.01;

dv1_B = @(t) -dv_diff;
dv2_B = @(t) dv_diff;

phi_ddot_pred = P.Kphi*2*dv_diff;

[tB_nl,  ZB_nl,  teB] = ode45(@(t, z)  NonlinearModel(z, P.v0 + dv1_B(t), P.v0 + dv2_B(t), 0, 0, 0, P), tspanA, z0, opt_nl);
[tB_lin, dZB_lin]     = ode45(@(t, dz) dualRotorLinearModel(dz, dv1_B(t), dv2_B(t), 0, 0, 0, P), tspanA, z0_delta, opt_lin);

if ~isempty(teB)
    fprintf('Test B ground contact: t = %.4f s\n', teB(1));
end

ZB_lin = dZB_lin + z0;

% Calculate accelerations
ZdotB_nl  = zeros(size(ZB_nl'));
ZdotB_lin = zeros(size(dZB_lin'));

for k = 1:length(tB_nl)
    ZdotB_nl(:, k)  = NonlinearModel(ZB_nl(k, :), P.v0 + dv1_B(tB_nl(k)), P.v0 + dv2_B(tB_nl(k)), 0, 0, 0, P);
end
for k = 1:length(tB_lin)
    ZdotB_lin(:, k) = dualRotorLinearModel(dZB_lin(k, :), dv1_B(tB_lin(k)), dv2_B(tB_lin(k)), 0, 0, 0, P);
end

% Graphs
fA3b = figure('Name', 'Differential Voltage Change');
subplot(2,2,1);
plot(tB_nl, ZdotB_nl(6, :), 'b', 'LineWidth', 1.5); hold on;
plot(tB_lin, ZdotB_lin(6, :), 'r--', 'LineWidth', 1.5);
yline(phi_ddot_pred, 'k:', 'LineWidth', 1.2);
xline(P.tau_m, 'g--', 'LineWidth', 1.2);
grid on; ylabel('$\ddot{\phi}$ (rad/s$^2$)', 'Interpreter', 'latex');
legend('Nonlinear', 'Linear', 'Prediction', '\tau_m', 'Location', 'best');
title('Angular Accel');

subplot(2,2,2);
plot(tB_nl, rad2deg(ZB_nl(:, 5)), 'b', 'LineWidth', 1.5); hold on;
plot(tB_lin, rad2deg(ZB_lin(:, 5)), 'r--', 'LineWidth', 1.5);
grid on; ylabel('\phi (deg)');
legend('Nonlinear', 'Linear', 'Location', 'best');
title('Roll Angle');

subplot(2,2,3);
plot(tB_nl, ZB_nl(:, 1), 'b', 'LineWidth', 1.5); hold on;
plot(tB_lin, ZB_lin(:, 1), 'r--', 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('x (m)');
legend('Nonlinear', 'Linear', 'Location', 'best');
title('Horizontal Location');

subplot(2,2,4);
plot(tB_nl, ZB_nl(:, 3), 'b', 'LineWidth', 1.5); hold on;
plot(tB_lin, ZB_lin(:, 3), 'r--', 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('y (m)');
legend('Nonlinear', 'Linear', 'Location', 'best');
title('Altitude Deviation');

%% Different phi angles Part A - 4
% Different phi angles
phi_zero = [deg2rad(2), deg2rad(10), deg2rad(25)];

tspanPhi = [0,1];

fA4 = figure('Name', 'Different Initial Phi Angle Test');

for m = 1:length(phi_zero)
    z0_new = [0,0,1,0,phi_zero(m),0,P.omega0,P.omega0];
    z0_delta_new = [0,0,0,0,phi_zero(m),0,0,0];

    [t_nl_Phi, Z_nl_Phi, tePhi] = ode45(@(t, z) NonlinearModel(z, P.v0, P.v0, 0, 0, 0, P), tspanPhi, z0_new,opt_nl);
    [t_lin_Phi, d_Z_lin_Phi] = ode45(@(t, dz) dualRotorLinearModel(dz, 0, 0, 0, 0, 0, P), tspanPhi, z0_delta_new,opt_lin);

    if ~isempty(tePhi)
    fprintf('Ground Contact: t = %.4f s\n', tePhi(1));
    end

    Z_lin_Phi = d_Z_lin_Phi + z0;

    for l = (2*m-1):2*m
        subplot(3,2,l);
        if(mod(l,2) == 0)
            plot(t_nl_Phi, Z_nl_Phi(:, 3), 'b', 'LineWidth', 1.5); hold on;
            plot(t_lin_Phi, Z_lin_Phi(:, 3), 'r--', 'LineWidth', 1.5);
            ylabel('y (m)');
        else
            plot(t_nl_Phi, Z_nl_Phi(:, 1), 'b', 'LineWidth', 1.5); hold on;
            plot(t_lin_Phi, Z_lin_Phi(:, 1), 'r--', 'LineWidth', 1.5);
            ylabel('x (m)');
        end
        grid on;
        xlabel('time (s)');
        
        legend('Nonlinear', 'Linear', 'Location', 'best');
        title(sprintf('\\phi(0) = %.0f^\\circ', rad2deg(phi_zero(m))));
    end
    
end


saveFig(fA3a,'A3_common',cfg);
saveFig(fA3b,'A3_differential',cfg);
saveFig(fA4,'A4_initial_angles',cfg);
end

function [value, isterminal, direction] = groundEvent(~, z)
    value      = z(3);   % y = 0, Ground contact
    isterminal = 1;      
    direction  = -1;     
end
