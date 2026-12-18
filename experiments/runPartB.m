function runPartB(P,cfg)
% Part B: proportional feedback.

s  = tf('s');
Gy = P.Ky / (s^2 * (P.tau_m * s + 1));
Kp = [5, 10, 100];

% Poles for different Kp values
poles = rlocus(Gy,Kp);
disp(array2table(poles, 'VariableNames', compose("Kp_%d", Kp)));

% Root locus plot and locations of the poles for different Kp values
fB1 = figure('Name', 'Part B - Root Locus');
rlocus(Gy); hold on;
plot(real(poles), imag(poles), 'rx', 'MarkerSize', 8, 'LineWidth', 1.5);
title('Root Locus of G_y(s) with Closed-Loop Poles');
grid on;

% Unstable Step response for Kp = 5
fB2 = figure('Name', 'Part B - Unstable Step Response');
step(feedback(Kp(1) * Gy, 1), 0:0.01:6);
title(sprintf('Unstable Step Response (K_p = %d)', Kp(1)));
grid on;


saveFig(fB1,'B2_rlocus',cfg);
saveFig(fB2,'B2_unstable_step',cfg);
% B.1 and B.4: numerical confirmation of analytical Routh results.
fprintf('B.1 Routh first column: tau, 1, -tau*Ky*Kp, Ky*Kp (two sign changes).\n');
Gw = P.Ky/(s*(P.tau_m*s+1));
fprintf('B.4 speed feedback is stable for every positive Kp. Example poles:\n');
disp(pole(feedback(Kp(1)*Gw,1)));
end
