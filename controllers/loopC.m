function sys = loopC(g, K, P, tauD)
    tau = P.tau_m;
    Cu  = [-g.KP - g.KD/tauD, 0, 0, g.KD/tauD, g.KI];
    Du  = [g.KP*g.b, 0];
    A = [0 1 0 0 0;
         0 0 K/P.kv 0 0;
         0 0 -1/tau 0 0;
         1/tauD 0 0 -1/tauD 0;
         -1 0 0 0 0];
    B = [0 0; 0 1; 0 0; 0 0; 1 0];
    A(3,:) = A(3,:) + P.kv/tau*Cu;
    B(3,:) = B(3,:) + P.kv/tau*Du;
    C = [1 0 0 0 0; Cu];
    D = [0 0; Du];
    if g.KI == 0
        A = A(1:4,1:4);  B = B(1:4,:);  C = C(:,1:4);
    end
    sys = ss(A, B, C, D);
end
