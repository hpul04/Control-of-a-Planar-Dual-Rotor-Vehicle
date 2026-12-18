function o = simOpts(T, dt, phi0, ref, dist, xLoop, rateLimit)
o.T = T;  o.dt = dt;  o.phi0 = phi0;
o.ref = ref;  o.dist = dist;
o.xLoop = xLoop;  o.rateLimit = rateLimit;
o.verticalMode = 'PID';
o.wMax = Inf;
o.Td = 0;
end