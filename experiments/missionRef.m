function r = missionRef(t, P)
    if t < 5,      r = [0,    1];
    elseif t < 17, r = [P.a,  1 + P.h];
    elseif t < 29, r = [-P.a, 1 + P.h/2];
    else,          r = [0,    1];
    end
end
