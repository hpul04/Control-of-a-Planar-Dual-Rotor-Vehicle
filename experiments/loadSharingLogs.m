function L = loadSharingLogs(S)
% Convert two-vehicle simulation results into the
% signal format required by animator.m.

%% Common time vector

t = S.t;

%% Individual vehicle results

S1 = S.vehicle1;

S2 = S.vehicle2;

%% Vehicle 1 - Position and attitude

L.x_1 = [t S1.x];

L.y_1 = [t S1.y];

L.phi_1 = [t S1.phi];

%% Vehicle 1 - Rotor speeds

L.omega1_1 = [t S1.omega(:,1)];

L.omega2_1 = [t S1.omega(:,2)];

%% Vehicle 1 - Applied voltages

L.v1_1 = [t S1.v(:,1)];

L.v2_1 = [t S1.v(:,2)];

%% Vehicle 1 - Requested voltages

L.v1_cmd_1 = [t S1.vcmd(:,1)];

L.v2_cmd_1 = [t S1.vcmd(:,2)];

%% Vehicle 1 - Position references

L.x_ref_1 = [t S1.xref];

L.y_ref_1 = [t S1.yref];

%% Vehicle 2 - Position and attitude

L.x_2 = [t S2.x];

L.y_2 = [t S2.y];

L.phi_2 = [t S2.phi];

%% Vehicle 2 - Rotor speeds

L.omega1_2 = [t S2.omega(:,1)];

L.omega2_2 = [t S2.omega(:,2)];

%% Vehicle 2 - Applied voltages

L.v1_2 = [t S2.v(:,1)];

L.v2_2 = [t S2.v(:,2)];

%% Vehicle 2 - Requested voltages

L.v1_cmd_2 = [t S2.vcmd(:,1)];

L.v2_cmd_2 = [t S2.vcmd(:,2)];

%% Vehicle 2 - Position references

L.x_ref_2 = [t S2.xref];

L.y_ref_2 = [t S2.yref];

%% Payload drawing signals

L.xL = [t S.xL];

L.yL = [t S.yL];

L.thetaL = [t S.thetaL];

%% Center reference

L.xc_ref = [t S.xcRef];

L.yc_ref = [t S.ycRef];

%% Payload pickup fraction

L.alpha = [t S.alpha];

end