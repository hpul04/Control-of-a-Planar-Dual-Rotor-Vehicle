function z_dot = NonlinearModel(z, v1, v2, dx, dy, dphi, P)
% NONLINEARMODEL Nonlinear eight-state plant model for the dual-rotor term project.
%
% PARAMS 
%   z    -> state vector, z = [x, x_dot, y, y_dot, phi, phi_dot, omega1, omega2]
%   v1   -> Apllied voltage to the first motor, v2 -> Applied voltage to the second motor [V]
%   dx   -> external force in the x direction, dy -> external force in the y direction [N]
%   dphi -> external moment about the phi-axis [N*m]
%   P    -> teamParameters
%
% OUTPUT
%   time derivative of the state vector -> z_dot

% Voltage Constraints
v1 = min(max(0,v1),P.Vmax);
v2 = min(max(0,v2),P.Vmax);

w1 = z(7); 
w2 = z(8); 

x = z(1);
x_dot = z(2);
xd_dot = ((-P.kf*(w1^2 + w2^2)*sin(z(5)))/P.m) + dx/P.m;

y = z(3);
y_dot = z(4);
yd_dot = ((P.kf*(w1^2 + w2^2)*cos(z(5)))/P.m) - P.g + dy/P.m;

phi = z(5);
phi_dot = z(6);
phid_dot = ((P.l*P.kf*(w2^2 - w1^2))/P.J) + dphi/P.J;

w1_dot = (P.kv*v1 - w1)/P.tau_m;
w2_dot = (P.kv*v2 - w2)/P.tau_m;

z_dot = [x_dot; xd_dot; y_dot; yd_dot; phi_dot; phid_dot; w1_dot; w2_dot];

end
