function L = classicalLogs(S)
% Convert MATLAB mission results to the supplied animator's struct format.
t = S.t;
L.x = [t S.x]; L.y = [t S.y]; L.phi = [t S.phi];
L.v1 = [t S.v(:,1)]; L.v2 = [t S.v(:,2)];
L.v1_cmd = [t S.vcmd(:,1)]; L.v2_cmd = [t S.vcmd(:,2)];
L.x_ref = [t S.xref]; L.y_ref = [t S.yref]; L.phi_ref = [t S.phiRef];
if isfield(S,'omega')
    L.omega1 = [t S.omega(:,1)]; L.omega2 = [t S.omega(:,2)];
end
if isfield(S, 'vlim') && isfield(S, 'Td') && S.Td > 0
    L.v1_lim = [t S.vlim(:,1)];
    L.v2_lim = [t S.vlim(:,2)];
end
end
