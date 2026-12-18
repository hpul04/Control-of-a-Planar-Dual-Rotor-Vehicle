function S = simulateClassical(P, G, o)
    dt = o.dt;  N = round(o.T/dt) + 1;  t = (0:N-1)'*dt;
    v0 = P.v0;  tauD = G.tauD;
    zp = [0; 0; 1; 0; o.phi0; 0; P.omega0; P.omega0];
    v  = [v0; v0];
    Iy = 0;  xfy = 0;  xfp = o.phi0;  xfx = 0;
    r0 = o.ref(0);  fx = [r0(1) r0(1)];  fy = [r0(2)-1 r0(2)-1];
    alf = 1 - exp(-dt/tauD);
    if G.Tf > 0, aP = 1 - exp(-dt/G.Tf); end

    [X, VX, Yv, PHI, PR, XREF, YREF, IY] = deal(zeros(N,1));
    V = zeros(N,2);  VC = zeros(N,2); Z = zeros(N,8);
    S.ground = false;  kEnd = N;

    if ~strcmpi(o.verticalMode, 'PID')
        Cd = c2d(ss(o.Cw), dt, 'zoh');
        [Ac, Bc, Cc, Dc] = ssdata(Cd);
        xc = zeros(size(Ac,1),1);
    end

    if ~isfield(o, 'Td')
        o.Td = 0;
    end

    delaySteps = round(o.Td/dt);
    VL = zeros(N,2);

    WREF = zeros(N,1);

    for k = 1:N
        rc = o.ref(t(k));
        if G.Tf > 0
            fx(1) = fx(1) + aP*(rc(1) - fx(1));      fx(2) = fx(2) + aP*(fx(1) - fx(2));
            fy(1) = fy(1) + aP*(rc(2) - 1 - fy(1));  fy(2) = fy(2) + aP*(fy(1) - fy(2));
            xr = fx(2);  yr = fy(2);
        else
            xr = rc(1);  yr = rc(2) - 1;
        end
        x = zp(1);  y = zp(3);  phi = zp(5);  yp = y - 1;

        switch lower(o.verticalMode)
            case 'pid'
                uS = G.pid.KP*(G.pid.b*yr - yp) ...
                    - G.pid.KD*(yp - xfy)/tauD + Iy;

            case 'speed'
                wr = rc(2);
                ew = wr - zp(4);

                uS = Cc*xc + Dc*ew;
                xc = Ac*xc + Bc*ew;

                WREF(k) = wr;

            case 'cascade'
                wr = o.kh*(rc(2) - y);
                wr = max(-o.wMax, min(o.wMax, wr));
                ew = wr - zp(4);

                uS = Cc*xc + Dc*ew;
                xc = Ac*xc + Bc*ew;

                WREF(k) = wr;
        end

        if o.xLoop
            pr = -(G.gx(1)*(xr - x) - G.gx(2)*(x - xfx)/tauD);
            pr = min(G.phiRefMax, max(-G.phiRefMax, pr));
        else
            pr = 0;
        end
        uD = G.att.KP*(pr - phi) - G.att.KD*(phi - xfp)/tauD;

        vc = v0 + 0.5*[uS - uD; uS + uD];
        vs = min(P.Vmax, max(0, vc));
        if o.rateLimit
            v = v + min(P.Rv*dt, max(-P.Rv*dt, vs - v));
        else
            v = vs;
        end
        uSact = sum(v) - 2*v0;

        VL(k,:) = v.';

        if k > delaySteps
            vApplied = VL(k-delaySteps,:).';
        else
            vApplied = [v0; v0];
        end

        X(k) = x;  VX(k) = zp(2);  Yv(k) = y;  PHI(k) = phi;  PR(k) = pr;
        XREF(k) = rc(1);  YREF(k) = rc(2);  IY(k) = Iy;
        V(k,:) = vApplied.';  VC(k,:) = vc.'; Z(k,:) = zp.';

        if strcmpi(o.verticalMode, 'PID')
            Iy = Iy + dt*(G.pid.KI*(yr - yp) ...
                + G.aw*G.kaw*(uSact - uS));
        end

        xfy = xfy + alf*(yp - xfy);
        xfp = xfp + alf*(phi - xfp);
        xfx = xfx + alf*(x - xfx);

        d  = o.dist(t(k));
        k1 = plantRHS(zp, vApplied, P, d);
        k2 = plantRHS(zp + dt/2*k1, vApplied, P, d);
        k3 = plantRHS(zp + dt/2*k2, vApplied, P, d);
        k4 = plantRHS(zp + dt*k3, vApplied, P, d);
        zp = zp + dt/6*(k1 + 2*k2 + 2*k3 + k4);

        if zp(3) <= 0
            S.ground = true;  kEnd = k;
            break
        end
    end
    j = 1:kEnd;
    S.t = t(j);  S.x = X(j);  S.vx = VX(j);  S.y = Yv(j);  S.phi = PHI(j);
    S.phiRef = PR(j);  S.xref = XREF(j);  S.yref = YREF(j);  S.Iy = IY(j);
    S.v = V(j,:);  S.vcmd = VC(j,:);
    S.z = Z(j,:); S.wy = Z(j,4); S.omega = Z(j,7:8);
    S.wref = WREF(j);
    S.vlim = VL(j,:);
    S.Td = delaySteps*dt;
end
