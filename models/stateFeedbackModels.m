function M = stateFeedbackModels(P)
% Part H - State-space subsystem models.

%% Altitude subsystem

M.y.A = [0  1  0;
         0  0  P.kT/P.m;
         0  0 -1/P.tau_m];

M.y.B = [0;
         0;
         P.kv/P.tau_m];

M.y.H = [1 0 0];

%% Horizontal subsystem

M.x.A = [0  1  0     0  0;
         0  0 -P.g   0  0;
         0  0  0     1  0;
         0  0  0     0  P.l*P.kT/P.J;
         0  0  0     0 -1/P.tau_m];

M.x.B = [0;
         0;
         0;
         0;
         P.kv/P.tau_m];

M.x.H = [1 0 0 0 0];

%% Integral augmentation

for name = {'y', 'x'}

    s = M.(name{1});
    n = size(s.A, 1);

    s.Aa = [s.A zeros(n,1);
            -s.H 0];

    s.Ba = [s.B; 0];

    s.Br = [zeros(n,1); 1];

    s.Ha = [s.H 0];

    M.(name{1}) = s;

end

end