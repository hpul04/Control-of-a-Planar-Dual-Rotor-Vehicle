function S = simulateStateFeedback(P, H, G, o)
% Nonlinear simulation with integral state feedback.
% Supports arbitrary initial hover positions and time-varying mass.

dt = o.dt;

N = round(o.T/dt) + 1;

t = (0:N-1)'*dt;

%% Optional simulation settings

if ~isfield(o,'x0')
    o.x0 = 0;
end

if ~isfield(o,'y0')
    o.y0 = 1;
end

if ~isfield(o,'massFcn')
    o.massFcn = @(t) P.m;
end

if ~isfield(o,'integralY')
    o.integralY = true;
end

%% Initial conditions

zp = [o.x0;
      0;
      o.y0;
      0;
      o.phi0;
      0;
      P.omega0;
      P.omega0];

v = [P.v0; P.v0];

Iy = 0;
Ix = 0;

% Attitude filter for isolated altitude tests
xfp = o.phi0;

alf = 1 - exp(-dt/G.tauD);

%% Reference prefilter

r0 = o.ref(0);

fx = [r0(1)-o.x0, r0(1)-o.x0];

fy = [r0(2)-o.y0, r0(2)-o.y0];

if G.Tf > 0
    aP = 1 - exp(-dt/G.Tf);
end

%% Logging arrays

Z = zeros(N,8);

V = zeros(N,2);

VC = zeros(N,2);

REF = zeros(N,2);

REFfiltered = zeros(N,2);

IY = zeros(N,1);

IX = zeros(N,1);

MASS = zeros(N,1);

S.ground = false;

kEnd = N;

%% Time loop

for k = 1:N

    %% Reference

    rc = o.ref(t(k));

    if G.Tf > 0

        fx(1) = fx(1) ...
            + aP*(rc(1)-o.x0-fx(1));

        fx(2) = fx(2) ...
            + aP*(fx(1)-fx(2));

        fy(1) = fy(1) ...
            + aP*(rc(2)-o.y0-fy(1));

        fy(2) = fy(2) ...
            + aP*(fy(1)-fy(2));

        xr = fx(2);

        yr = fy(2);

    else

        xr = rc(1)-o.x0;

        yr = rc(2)-o.y0;

    end

    %% State transformation

    omegaSum = zp(7) + zp(8) - 2*P.omega0;

    omegaDiff = zp(8) - zp(7);

    zy = [zp(3)-o.y0;
          zp(4);
          omegaSum];

    zx = [zp(1)-o.x0;
          zp(2);
          zp(5);
          zp(6);
          omegaDiff];

    %% Altitude controller

    ey = yr - zy(1);

    uS = -H.y.K*zy;

    if o.integralY
        uS = uS + Iy;
    end

    %% Horizontal controller

    ex = xr - zx(1);

    if o.xLoop

        uD = -H.x.K*zx + Ix;

    else

        % Zero-reference attitude controller
        % for isolated altitude experiments.

        uD = -G.att.KP*zp(5) ...
             -G.att.KD*(zp(5)-xfp)/G.tauD;

    end

    %% Voltage mixer

    vc = P.v0 + 0.5*[uS-uD;
                     uS+uD];

    %% Voltage saturation

    vs = min(P.Vmax, max(0,vc));

    %% Rate limiter

    if o.rateLimit

        dv = vs-v;

        dv = min(P.Rv*dt, max(-P.Rv*dt,dv));

        v = v+dv;

    else

        v = vs;

    end

    %% Realized control inputs

    uSact = sum(v)-2*P.v0;

    uDact = v(2)-v(1);

    %% Logging

    Z(k,:) = zp.';

    V(k,:) = v.';

    VC(k,:) = vc.';

    REF(k,:) = rc(:).';

    REFfiltered(k,:) = ...
        [xr+o.x0, yr+o.y0];

    IY(k) = Iy;

    IX(k) = Ix;

    MASS(k) = o.massFcn(t(k));

    %% Ground contact and final sample

    if zp(3) <= 0

        S.ground = true;

        kEnd = k;

        break

    end

    if k == N
        break
    end

    %% Altitude integral action and anti-windup

    if o.integralY

        Iy = Iy + dt*(H.y.KI*ey ...
            + H.aw*H.kawY*(uSact-uS));

    else

        Iy = 0;

    end

    %% Horizontal integral action and anti-windup

    if o.xLoop

        Ix = Ix + dt*(H.x.KI*ex ...
            + H.aw*H.kawX*(uDact-uD));

    end

    xfp = xfp + alf*(zp(5)-xfp);

    %% External disturbance

    d = o.dist(t(k));

    %% Actual plant parameters for RK4

    P1 = P;
    P1.m = MASS(k);

    P2 = P;
    P2.m = o.massFcn(t(k)+dt/2);

    P4 = P;
    P4.m = o.massFcn(t(k)+dt);

    %% Nonlinear plant: RK4

    k1 = plantRHS(zp, v, P1, d);

    k2 = plantRHS(zp+dt*k1/2, v, P2, d);

    k3 = plantRHS(zp+dt*k2/2, v, P2, d);

    k4 = plantRHS(zp+dt*k3, v, P4, d);

    zp = zp + dt*(k1+2*k2+2*k3+k4)/6;

end

%% Simulation output

j = 1:kEnd;

S.t = t(j);

S.z = Z(j,:);

S.x = Z(j,1);
S.vx = Z(j,2);

S.y = Z(j,3);
S.wy = Z(j,4);

S.phi = Z(j,5);

S.v = V(j,:);

S.vcmd = VC(j,:);

S.xref = REF(j,1);

S.yref = REF(j,2);

S.xrefFiltered = REFfiltered(j,1);

S.yrefFiltered = REFfiltered(j,2);

S.Iy = IY(j);

S.Ix = IX(j);

S.omega = Z(j,7:8);

S.mass = MASS(j);

end