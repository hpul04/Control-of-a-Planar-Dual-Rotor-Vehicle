function S = simulateLoadSharing(P,H,G,dt,mode,integralY)
% Part I - Two-vehicle load-sharing simulation.
%
% mode = 'mission' : Full 50 s mission
% mode = 'pickup'  : Short 20 s pickup-only test
%
% integralY = true  : With altitude integral action
% integralY = false : Without altitude integral action

%% Default settings

if nargin < 5 || isempty(mode)
    mode = 'mission';
end

if nargin < 6
    integralY = true;
end

mode = validatestring(mode, {'mission','pickup'});

%% Mission duration

switch mode

    case 'mission'
        T = 50;

    case 'pickup'
        T = 20;

end

%% Payload pickup model

alpha = @(t) min(max(t-4,0),1);

massFcn = @(t) P.m + (P.mL/2)*alpha(t);

%% Vehicle reference functions

ref1 = @(t) vehicleReference(t,P,mode,1);

ref2 = @(t) vehicleReference(t,P,mode,2);

%% Disturbance functions

if strcmp(mode,'mission')

    % Gust acts on vehicle 1 only.
    % Disturbance forces are based on nominal mass.

    dist1 = @(t) [ ...
        0.03*P.m*P.g*(t >= 25 && t < 26), ...
       -0.05*P.m*P.g*(t >= 25 && t < 26), ...
        0];

else

    % No gust in the pickup-only experiment.

    dist1 = @(t) [0 0 0];

end

dist2 = @(t) [0 0 0];

%% Vehicle 1 simulation options

o1 = simOpts(T,dt,0,ref1,dist1,true,true);

o1.x0 = -P.D/2;

o1.y0 = 1.5;

o1.massFcn = massFcn;

o1.integralY = integralY;

%% Vehicle 2 simulation options

o2 = simOpts(T,dt,0,ref2,dist2,true,true);

o2.x0 = P.D/2;

o2.y0 = 1.5;

o2.massFcn = massFcn;

o2.integralY = integralY;

%% Nonlinear simulations

S1 = simulateStateFeedback(P,H,G,o1);

S2 = simulateStateFeedback(P,H,G,o2);

%% Common simulation interval
% If either simulation terminates early due to ground contact,
% use the common valid time interval.

N = min(numel(S1.t),numel(S2.t));

S1 = trimSimulation(S1,N);

S2 = trimSimulation(S2,N);

S.t = S1.t;

assert(isequal(S1.t,S2.t), ...
    'Vehicle simulation time vectors do not match.');

%% Store individual vehicle results

S.vehicle1 = S1;

S.vehicle2 = S2;

%% Center position

S.xc = 0.5*(S1.x + S2.x);

S.yc = 0.5*(S1.y + S2.y);

%% Center references

S.xcRef = 0.5*(S1.xref + S2.xref);

S.ycRef = 0.5*(S1.yref + S2.yref);

%% Center tracking errors

S.exc = S.xcRef - S.xc;

S.eyc = S.ycRef - S.yc;

%% Horizontal separation

S.separation = S2.x - S1.x;

S.eD = S.separation - P.D;

%% Height difference

S.deltaY = S2.y - S1.y;

%% Coordination angle

S.thetaCoord = atan2(S.deltaY,S.separation);

%% Payload drawing coordinates

S.xL = S.xc;

S.yL = S.yc - P.hc;

S.thetaL = S.thetaCoord;

%% Load fraction and effective mass

S.alpha = alpha(S.t);

S.mass = massFcn(S.t);

%% Simulation status

S.ground = S1.ground || S2.ground;

S.complete = abs(S.t(end)-T) < dt/2;

S.mode = mode;

S.integralY = integralY;

end


%% Individual vehicle references

function r = vehicleReference(t,P,mode,vehicleNumber)

    %% Center reference

    if strcmp(mode,'pickup')

        xcRef = 0;

        ycRef = 1.5;

    else

        if t < 8

            xcRef = 0;
            ycRef = 1.5;

        elseif t < 20

            xcRef = 0;
            ycRef = 1.5 + P.h;

        elseif t < 32

            xcRef = P.a;
            ycRef = 1.5 + P.h;

        else

            xcRef = P.a;
            ycRef = 1.5;

        end

    end

    %% Vehicle reference

    if vehicleNumber == 1

        r = [xcRef-P.D/2, ycRef];

    else

        r = [xcRef+P.D/2, ycRef];

    end

end


%% Trim simulation to common time interval

function S = trimSimulation(S,N)

    fields = { ...
        't', ...
        'z', ...
        'x', ...
        'vx', ...
        'y', ...
        'wy', ...
        'phi', ...
        'v', ...
        'vcmd', ...
        'xref', ...
        'yref', ...
        'xrefFiltered', ...
        'yrefFiltered', ...
        'Iy', ...
        'Ix', ...
        'omega', ...
        'mass'};

    for k = 1:numel(fields)

        name = fields{k};

        data = S.(name);

        S.(name) = data(1:N,:);

    end

end