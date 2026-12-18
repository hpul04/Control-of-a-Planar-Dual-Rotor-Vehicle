function H = stateFeedbackGains(P)
% Part H - Controllability and pole placement.

M = stateFeedbackModels(P);

%% Desired closed-loop poles

pY = [-2 -2.8 -4 -12];

pX = [-1.2 -1.8 -2.5 -4 -6 -12];

%% State scaling

Sy = diag([1 1 P.omega0 1]);

Sx = diag([1 1 1 1 P.omega0 1]);

%% Controller designs

H.y = designController(M.y, pY, Sy, 'Altitude');

H.x = designController(M.x, pX, Sx, 'Horizontal');

%% Anti-windup settings

H.kawY = 3;
H.kawX = 3;

H.aw = true;

end


function C = designController(M, p, S, name)

%% Controllability

Co = ctrb(M.A, M.B);

Coa = ctrb(M.Aa, M.Ba);

fprintf('\n--- %s subsystem ---\n', name);

fprintf('Original rank  : %d / %d\n', ...
    rank(Co), size(M.A,1));

fprintf('Augmented rank : %d / %d\n', ...
    rank(Coa), size(M.Aa,1));

fprintf('Original condition number  : %.4e\n', ...
    cond(Co));

fprintf('Augmented condition number : %.4e\n', ...
    cond(Coa));

%% Scaled augmented system

As = S \ M.Aa * S;

Bs = S \ M.Ba;

Cos = ctrb(As, Bs);

fprintf('Scaled augmented rank : %d / %d\n', ...
    rank(Cos), size(As,1));

fprintf('Scaled condition number : %.4e\n', ...
    cond(Cos));

assert(rank(Cos) == size(As,1), ...
    'Augmented system is not numerically controllable.');

%% Pole placement

Ks = place(As, Bs, p);

Ka = Ks / S;

%% Store controller

C = M;

C.Ka = Ka;

C.K = Ka(1:end-1);

C.KI = -Ka(end);

C.desiredPoles = p;

C.Acl = M.Aa - M.Ba*Ka;

C.actualPoles = eig(C.Acl);

fprintf('Augmented gain Ka:\n');

disp(C.Ka);

fprintf('Integral gain KI = %.8f\n', C.KI);

fprintf('Desired poles:\n');

disp(p.');

fprintf('Actual poles:\n');

disp(C.actualPoles);

assert(all(real(C.actualPoles) < 0), ...
    'Closed-loop system is unstable.');

poleError = max(abs(sort(C.actualPoles) - sort(p(:))));

assert(poleError < 1e-5, ...
    'Pole placement verification failed.');

fprintf('Maximum pole error = %.4e\n', poleError);

end