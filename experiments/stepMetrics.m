function [Mp, Ts] = stepMetrics(t, y, A, t0)
    Mp  = max(0, (max(y) - A)/A*100);
    idx = find(t >= t0 & abs(y - A) > 0.02*abs(A), 1, 'last');
    if isempty(idx), Ts = 0; elseif idx == numel(t), Ts = NaN; else, Ts = t(idx+1) - t0; end
end
