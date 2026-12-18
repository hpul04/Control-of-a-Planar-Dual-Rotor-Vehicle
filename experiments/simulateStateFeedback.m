function S = simulateStateFeedback(P, H, G, o)
% Nonlinear simulation with integral state feedback.

dt = o.dt;

N = round(o.T/dt) + 1;

t = (0:N-1)'*dt;

%% Initial conditions

zp = [0;
      0;
      1;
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
% Use the same processing as simulateClassical.

r0 = o.ref(0);

fx = [r0(1) r0(1)];

fy = [r0(2)-1 r0(2)-1];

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

S.ground = false;

kEnd = N;

%% Time loop

for k = 1:N

    %% Reference

    rc = o.ref(t(k));

    if G.Tf > 0

        fx(1) = fx(1) + aP*(rc(1)-fx(1));

        fx(2) = fx(2) + aP*(fx(1)-fx(2));

        fy(1) = fy(1) + aP*(rc(2)-1-fy(1));

        fy(2) = fy(2) + aP*(fy(1)-fy(2));

        xr = fx(2);

        yr = fy(2);

    else

        xr = rc(1);

        yr = rc(2)-1;

    end

    %% State transformation

    omegaSum = zp(7) + zp(8) - 2*P.omega0;

    omegaDiff = zp(8) - zp(7);

    zy = [zp(3)-1;
          zp(4);
          omegaSum];

    zx = [zp(1);
          zp(2);
          zp(5);
          zp(6);
          omegaDiff];

    %% Altitude controller

    ey = yr - zy(1);

    uS = -H.y.K*zy + Iy;

    %% Horizontal controller

    ex = xr - zx(1);

    if o.xLoop

        uD = -H.x.K*zx + Ix;

    else

        % Same zero-reference attitude controller as
        % the classical isolated altitude experiment.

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

    REFfiltered(k,:) = [xr yr+1];

    IY(k) = Iy;

    IX(k) = Ix;

    %% Ground contact and final sample

    if zp(3) <= 0

        S.ground = true;

        kEnd = k;

        break

    end

    if k == N
        break
    end

    %% Anti-windup

    Iy = Iy + dt*(H.y.KI*ey ...
        + H.aw*H.kawY*(uSact-uS));

    if o.xLoop

        Ix = Ix + dt*(H.x.KI*ex ...
            + H.aw*H.kawX*(uDact-uD));

    end

    xfp = xfp + alf*(zp(5)-xfp);

    %% Nonlinear plant: RK4

    d = o.dist(t(k));

    k1 = plantRHS(zp, v, P, d);

    k2 = plantRHS(zp+dt*k1/2, v, P, d);

    k3 = plantRHS(zp+dt*k2/2, v, P, d);

    k4 = plantRHS(zp+dt*k3, v, P, d);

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

end