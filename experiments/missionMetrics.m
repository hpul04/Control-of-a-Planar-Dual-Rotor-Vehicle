function R = missionMetrics(S, P)
    t  = S.t;  dt = t(2) - t(1);
    ex = S.x - S.xref;  ey = S.y - S.yref;
    R.rms_ex      = sqrt(mean(ex.^2));
    R.rms_ey      = sqrt(mean(ey.^2));
    R.final_ex    = ex(end);
    R.final_ey    = ey(end);
    R.max_phi_deg = rad2deg(max(abs(S.phi)));
    R.min_y       = min(S.y);
    R.peak_V      = max(S.v(:));
    if isfield(S, 'vlim')
        lim       = abs(S.vlim - S.vcmd) > 1e-9;
    else
        lim       = abs(S.v - S.vcmd) > 1e-9;
    end
    R.lim_frac_1  = mean(lim(:,1));
    R.lim_frac_2  = mean(lim(:,2));
    R.Eu          = trapz(t, sum((S.v - P.v0).^2, 2));
    w = t >= 10 & t < 17;
    R.pulse_peak = NaN; if any(w), R.pulse_peak = max(abs(S.x(w) - P.a)); end
    idx = find(t >= 11 & t < 17 & abs(S.x - P.a) > 0.05, 1, 'last');
    if t(end) < 17,          R.pulse_return = NaN;
    elseif isempty(idx),          R.pulse_return = 0;
    elseif t(idx) + dt >= 17, R.pulse_return = NaN;
    else,                     R.pulse_return = t(idx) + dt - 10;
    end
end
