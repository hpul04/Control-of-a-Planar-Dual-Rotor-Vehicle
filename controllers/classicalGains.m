function G = classicalGains(P)
% Original C-E nominal coefficient-matching gains.
tau  = P.tau_m;
tauD = 0.01;
G.tauD = tauD;

pd = @(K,wn,z) deal(tau*(1/tau-2*z*wn)*wn^2/K, ...
                    tau*(wn^2+2*z*wn*(1/tau-2*z*wn))/K);
[G.att.KP, G.att.KD] = pd(P.Kphi, 4, 0.7);  G.att.KI = 0;  G.att.b = 1;
[G.alt.KP, G.alt.KD] = pd(P.Ky,   2, 0.7);  G.alt.KI = 0;  G.alt.b = 1;

wn = 3; z = 0.7; p3 = 1.5; p4 = 1/tau - 2*z*wn - p3;
c  = conv(conv([1 2*z*wn wn^2], [1 p3]), [1 p4]);
G.pid.KD = tau*c(3)/P.Ky;  G.pid.KP = tau*c(4)/P.Ky;  G.pid.KI = tau*c(5)/P.Ky;
G.pid.b  = 0.5;

G.xTun = [0.5 0.80;
          0.7 0.75;
          1.2 0.80];
G.xSel = 2;
G.gx   = [G.xTun(G.xSel,1)^2/P.g, 2*G.xTun(G.xSel,2)*G.xTun(G.xSel,1)/P.g];
G.phiRefMax = deg2rad(20);

Ti = G.pid.KP/G.pid.KI;  Td = G.pid.KD/G.pid.KP;
G.kaw = 1/sqrt(Ti*Td);
G.aw  = true;
G.Tf  = 0;

end
