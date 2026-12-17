function sys = xloop(KPx, KDx, att, P, tauD)
    Cr = [KPx + KDx/tauD, 0, 0, 0, 0, 0, -KDx/tauD];   Dr = -KPx;
    Cu = att.KP*Cr + [0 0 -att.KP-att.KD/tauD 0 0 att.KD/tauD 0];
    Du = att.KP*Dr;
    A = [0 1 0 0 0 0 0;
         0 0 -P.g 0 0 0 0;
         0 0 0 1 0 0 0;
         0 0 0 0 P.Kphi/P.kv 0 0;
         0 0 0 0 -1/P.tau_m 0 0;
         0 0 1/tauD 0 0 -1/tauD 0;
         1/tauD 0 0 0 0 0 -1/tauD];
    B = zeros(7,1);
    A(5,:) = A(5,:) + P.kv/P.tau_m*Cu;
    B(5)   = P.kv/P.tau_m*Du;
    C = [1 0 0 0 0 0 0; 0 0 1 0 0 0 0; Cr; Cu];
    D = [0; 0; Dr; Du];
    sys = ss(A, B, C, D);
end
