function z_delta_dot = LinearModel(z_delta, v1_delta, v2_delta, dx, dy, dphi, P)
phi = z_delta(5);
w1_delta = z_delta(7);
w2_delta = z_delta(8);

x_delta_dot = z_delta(2);
x_delta_ddot = -P.g*phi + dx/P.m;

y_delta_dot = z_delta(4);
y_delta_ddot = (P.kT*(w1_delta + w2_delta))/P.m + dy/P.m;

phi_dot = z_delta(6);
phi_ddot = (P.l*P.kT*(w2_delta - w1_delta))/P.J + dphi/P.J;

w1_delta_dot = (P.kv*v1_delta - w1_delta)/P.tau_m;
w2_delta_dot = (P.kv*v2_delta - w2_delta)/P.tau_m;

z_delta_dot = [x_delta_dot; x_delta_ddot; y_delta_dot; y_delta_ddot; ...
    phi_dot; phi_ddot; w1_delta_dot; w2_delta_dot];

end