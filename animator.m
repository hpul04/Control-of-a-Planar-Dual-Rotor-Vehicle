function varargout = animator(simOut, P, varargin)
%ANIMATOR  Replay a dual-rotor simulation from its logged signals.
%
%   animator(simOut, P) replays the simulation in simOut using the logged
%   signal names of Section 4 of the project statement and the parameter
%   structure P = teamParameters(teamNumber). The mode (one or two vehicles)
%   is chosen from the signal names: 'x' for one vehicle, 'x_1' and 'x_2'
%   for two. The animator only reads the logs. It does not simulate anything
%   and does not change the results.
%
%   simOut can be
%     - the Simulink.SimulationData.SimulationOutput returned by sim(...),
%     - its logsout Dataset, or
%     - a struct whose fields are named like the logged signals, each a
%       timeseries, a struct with fields Time and Data, or an N-by-2 array
%       [t, value]. This is handy for data produced by a MATLAB script.
%
%   Options (name-value pairs):
%     'Speed'          playback speed factor (default 1)
%     'FPS'            frames per second (default 30)
%     'TimeRange'      [t0 t1], the part of the run to replay (default: all)
%     'Trail'          length of the drawn path in seconds (default Inf)
%     'Title'          text shown above the plot
%     'Play'           false to skip playback, for example when only
%                      snapshots are needed (default true)
%     'Snapshots'      vector of times; a PNG of each frame is saved
%     'SnapshotPrefix' file name prefix for snapshots (default 'animator')
%     'Video'          file name; writes an MPEG-4 video instead of playing
%                      in real time (MATLAB only)
%
%   Keys during playback: space pauses and resumes, q stops.
%
%   animator('demo') and animator('demo2') play synthetic data (no control
%   involved) so you can check the animator before your model is ready.
%
%   fig = animator(...) returns the figure handle.
%
%   Example:
%     P = teamParameters(teamNumber);
%     simOut = sim("dual_rotor_project.slx");
%     animator(simOut, P);
%     animator(simOut, P, 'Speed', 2, 'Snapshots', [5 17 29]);
%
%   KON 314E Control System Design, term project - Fall 2026-2027.
%   Author: Res. Asst. Murat Furkan Mansur

if nargin < 2
    P = [];
end
if ischar(simOut) && any(strcmpi(simOut, {'demo', 'demo2'}))
    if isempty(P)
        P = defaultParameters();
    end
    simOut = demoData(P, strcmpi(simOut, 'demo2'));
end
if ~isstruct(P)
    error('animator:args', 'Call animator(simOut, P) with P = teamParameters(teamNumber).');
end

opt  = parseOptions(varargin{:});
prm  = animatorParameters(P);
ds   = resolveSource(simOut);
names = signalNames(ds);

twoVeh = any(strcmp(names, 'x_1')) || any(strcmp(names, 'x_2'));
if twoVeh
    suf = {'_1', '_2'};
elseif any(strcmp(names, 'x'))
    suf = {''};
else
    error('animator:mode', ['No position signal found. Log ''x'' and ''y'' for one ', ...
        'vehicle, or ''x_1'', ''x_2'', ''y_1'', ''y_2'' for two vehicles.']);
end
nV = numel(suf);

% ---------------------------------------------------------------- read logs
required = {};
for i = 1:nV
    required = [required, strcat({'x', 'y', 'phi', 'v1', 'v2'}, suf{i})]; %#ok<AGROW>
end
if twoVeh
    required = [required, {'xL', 'yL', 'thetaL'}];
end
missing = required(~ismember(required, names));
if ~isempty(missing)
    error('animator:missing', 'Required signal(s) not logged: %s.', strjoin(missing, ', '));
end

perVehicle = {'x', 'y', 'phi', 'v1', 'v2', 'v1_cmd', 'v2_cmd', 'v1_lim', 'v2_lim', ...
              'omega1', 'omega2', 'x_ref', 'y_ref', 'phi_ref', 'wy', 'wy_ref'};
common = {'xL', 'yL', 'thetaL', 'alpha', 'xc_ref', 'yc_ref', 'Vmax'};
wanted = common;
for i = 1:nV
    wanted = [wanted, strcat(perVehicle, suf{i})]; %#ok<AGROW>
end
raw = struct();
for i = 1:numel(wanted)
    if ismember(wanted{i}, names)
        [t, v] = readSignal(ds, wanted{i});
        raw.(wanted{i}) = struct('t', t, 'v', v);
    end
end

% ------------------------------------------------------- playback time grid
t0 = -Inf; t1 = Inf;
for i = 1:numel(required)
    s = raw.(required{i});
    t0 = max(t0, s.t(1));
    t1 = min(t1, s.t(end));
end
if ~isempty(opt.TimeRange)
    t0 = max(t0, opt.TimeRange(1));
    t1 = min(t1, opt.TimeRange(2));
end
if ~(t1 > t0)
    error('animator:time', 'The required signals do not share a common time interval.');
end
dtPlay = opt.Speed / opt.FPS;
tg = (t0:dtPlay:t1).';
if tg(end) < t1 - 1e-9
    tg(end + 1) = t1;
end
N = numel(tg);

stepLike = {'x_ref', 'y_ref', 'phi_ref', 'wy_ref', 'xc_ref', 'yc_ref', 'Vmax'};
R = struct();
fn = fieldnames(raw);
for i = 1:numel(fn)
    base = regexprep(fn{i}, '_[12]$', '');
    if any(strcmp(base, stepLike))
        method = 'previous';
    else
        method = 'linear';
    end
    R.(fn{i}) = resampleSignal(raw.(fn{i}), tg, method);
end

if isfield(R, 'Vmax')
    VmaxT = R.Vmax;
else
    VmaxT = prm.Vmax * ones(N, 1);
end

% per-vehicle derived quantities
veh = struct([]);
for i = 1:nV
    s = suf{i};
    V.x = R.(['x' s]);  V.y = R.(['y' s]);  V.phi = R.(['phi' s]);
    V.v1 = R.(['v1' s]); V.v2 = R.(['v2' s]);
    V.xr = optionalSignal(R, ['x_ref' s]);
    V.yr = optionalSignal(R, ['y_ref' s]);
    V.phr = optionalSignal(R, ['phi_ref' s]);
    V.w = optionalSignal(R, ['wy' s]);
    V.wr = optionalSignal(R, ['wy_ref' s]);
    % thrust of each rotor relative to its hover value
    if isfield(R, ['omega1' s]) && isfield(R, ['omega2' s])
        V.f1 = (R.(['omega1' s]) / prm.omega0).^2;
        V.f2 = (R.(['omega2' s]) / prm.omega0).^2;
    else
        V.f1 = (V.v1 / prm.v0).^2;
        V.f2 = (V.v2 / prm.v0).^2;
    end
    % voltage limiting: compare the limited (pre-delay) voltage with the request
    V.lim1 = limitedFlag(R, 'v1', s, V.v1);
    V.lim2 = limitedFlag(R, 'v2', s, V.v2);
    if isempty(veh)
        veh = V;
    else
        veh(i) = V;
    end
end

% ------------------------------------------------------------------ figure
isOct = exist('OCTAVE_VERSION', 'builtin') ~= 0;
if isOct
    mono = 'Monospace';
else
    mono = 'FixedWidth';
end
colV = [0.12 0.37 0.66; 0.18 0.55 0.34];
colBad = [0.85 0.10 0.10];
colRef = [0.55 0.55 0.55];

fig = figure('Name', 'Dual-rotor animator', 'NumberTitle', 'off', 'Color', 'w', ...
             'Position', [80 80 1100 620]);
ax = axes('Parent', fig, 'Position', [0.06 0.09 0.60 0.83]);
hold(ax, 'on'); box(ax, 'on'); grid(ax, 'on');
xlabel(ax, 'x (m)'); ylabel(ax, 'y (m)');

% axis limits from everything that will be drawn
allx = []; ally = [];
for i = 1:nV
    allx = [allx; veh(i).x; veh(i).xr]; %#ok<AGROW>
    ally = [ally; veh(i).y; veh(i).yr]; %#ok<AGROW>
end
if twoVeh
    allx = [allx; R.xL - prm.D / 2; R.xL + prm.D / 2];
    ally = [ally; R.yL];
end
allx = allx(isfinite(allx)); ally = ally(isfinite(ally));
pad = max(0.5, 3 * prm.l);
xl = [min(allx) - pad, max(allx) + pad];
yl = [min(-0.2, min(ally) - pad), max(ally) + pad];
if diff(xl) < 1.2 * diff(yl)          % avoid a narrow plot for mostly vertical runs
    xl = mean(xl) + 0.6 * diff(yl) * [-1 1];
end
patch(ax, [xl(1); xl(2); xl(2); xl(1)], [yl(1); yl(1); 0; 0], 'k', 'FaceColor', [0.86 0.81 0.72], ...
      'EdgeColor', 'none');
line(ax, xl, [0 0], 'Color', [0.45 0.38 0.28], 'LineWidth', 1);
set(ax, 'XLim', xl, 'YLim', yl, 'DataAspectRatio', [1 1 1], 'Layer', 'top');

h = struct();
for i = 1:nV
    if ~isempty(veh(i).xr)
        line(ax, veh(i).xr, veh(i).yr, 'Color', colRef, 'LineStyle', '--', 'LineWidth', 0.8);
        h(i).ref = line(ax, NaN, NaN, 'LineStyle', 'none', 'Marker', 'x', ...
                        'MarkerSize', 9, 'LineWidth', 1.5, 'Color', colRef);
    else
        h(i).ref = [];
    end
    h(i).path = line(ax, NaN, NaN, 'Color', colV(i, :), 'LineWidth', 1);
    hT = cell(1, 2); hH = cell(1, 2); hR = cell(1, 2);
    for j = 1:2
        hT{j} = line(ax, NaN, NaN, 'Color', [0.88 0.62 0.24], 'LineWidth', 1.8);
        hH{j} = patch(ax, NaN(3, 1), NaN(3, 1), 'k', 'FaceColor', [0.88 0.62 0.24], 'EdgeColor', 'none');
        hR{j} = line(ax, NaN, NaN, 'Color', [0.2 0.2 0.2], 'LineWidth', 2.5);
    end
    h(i).thrust = [hT{:}];
    h(i).head = [hH{:}];
    h(i).rotor = [hR{:}];
    h(i).body = line(ax, NaN, NaN, 'Color', colV(i, :), 'LineWidth', 3.5);
    h(i).motors = line(ax, NaN, NaN, 'LineStyle', 'none', 'Marker', 'o', ...
                       'MarkerSize', 5, 'MarkerFaceColor', [0.15 0.15 0.15], 'Color', [0.15 0.15 0.15]);
    h(i).cm = line(ax, NaN, NaN, 'LineStyle', 'none', 'Marker', 'o', 'MarkerSize', 5, ...
                   'MarkerFaceColor', 'k', 'Color', 'k');
    if twoVeh
        h(i).label = text(ax, NaN, NaN, sprintf('%d', i), 'Color', colV(i, :), ...
                          'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    end
end
if twoVeh
    hRope = line(ax, [NaN NaN; NaN NaN], [NaN NaN; NaN NaN], 'Color', [0.45 0.45 0.45], ...
                 'LineWidth', 0.8);
    hBar = line(ax, NaN, NaN, 'Color', [0.30 0.30 0.30], 'LineWidth', 5);
end

baseTitle = opt.Title;
if isempty(baseTitle)
    if twoVeh
        baseTitle = 'Simplified load-sharing benchmark';
    else
        baseTitle = 'Dual-rotor vehicle';
    end
    if isfield(P, 'teamNumber')
        baseTitle = sprintf('%s, team %d', baseTitle, P.teamNumber);
    end
end
hTitle = title(ax, baseTitle);

% ------------------------------------------------------------------ HUD
hud = axes('Parent', fig, 'Position', [0.69 0.09 0.29 0.83], 'XLim', [0 1], 'YLim', [0 1]);
axis(hud, 'off'); hold(hud, 'on');
txt = @(y, s) text(hud, 0, y, s, 'FontName', mono, 'FontSize', 9, ...
                   'VerticalAlignment', 'middle', 'Interpreter', 'none');
hudTime = txt(0.98, '');
set(hudTime, 'FontWeight', 'bold', 'FontSize', 11);
if twoVeh
    dy = 0.042; y0 = 0.92;
else
    dy = 0.05; y0 = 0.90;
end
yy = y0;
for i = 1:nV
    if twoVeh
        hh = txt(yy, sprintf('Vehicle %d', i));
        set(hh, 'FontWeight', 'bold', 'Color', colV(i, :));
        yy = yy - dy;
    end
    hd(i).x = txt(yy, ''); yy = yy - dy;   %#ok<AGROW>
    hd(i).y = txt(yy, ''); yy = yy - dy;   %#ok<AGROW>
    hd(i).phi = txt(yy, ''); yy = yy - dy; %#ok<AGROW>
    if ~isempty(veh(i).w)
        hd(i).w = txt(yy, ''); yy = yy - dy; %#ok<AGROW>
    else
        hd(i).w = [];  %#ok<AGROW>
    end
    hB = cell(1, 2); hV = cell(1, 2);
    for j = 1:2
        text(hud, 0, yy, sprintf('V%d', j), 'FontName', mono, 'FontSize', 9, ...
             'VerticalAlignment', 'middle');
        patch(hud, [0.12; 0.72; 0.72; 0.12], yy + [-0.013; -0.013; 0.013; 0.013], 'k', ...
              'FaceColor', [0.92 0.92 0.92], 'EdgeColor', [0.6 0.6 0.6]);
        hB{j} = patch(hud, [0.12; 0.12; 0.12; 0.12], yy + [-0.013; -0.013; 0.013; 0.013], 'k', ...
                      'FaceColor', colV(i, :), 'EdgeColor', 'none');
        hV{j} = text(hud, 0.75, yy, '', 'FontName', mono, 'FontSize', 9, ...
                     'VerticalAlignment', 'middle');
        yy = yy - dy;
    end
    hd(i).bar = [hB{:}]; %#ok<AGROW>
    hd(i).val = [hV{:}]; %#ok<AGROW>
    yy = yy - dy / 3;
end
if twoVeh
    hh = txt(yy, 'Coordination'); set(hh, 'FontWeight', 'bold'); yy = yy - dy;
    hc.theta = txt(yy, ''); yy = yy - dy;
    hc.eD = txt(yy, '');    yy = yy - dy;
    hc.gap = txt(yy, '');   yy = yy - dy;
    hc.alpha = txt(yy, ''); yy = yy - dy; %#ok<NASGU>
end
hudStatus = text(hud, 0, 0.03, '', 'FontName', mono, 'FontSize', 9, 'Color', colBad, ...
                 'FontWeight', 'bold', 'VerticalAlignment', 'bottom', 'Interpreter', 'none');
text(hud, 0, -0.04, 'space: pause   q: stop', 'FontSize', 8, 'Color', [0.5 0.5 0.5]);

% ------------------------------------------------------------- draw frame
    function drawFrame(k)
        status = {};
        for ii = 1:nV
            Vk = veh(ii);
            c = [Vk.x(k); Vk.y(k)];
            ph = Vk.phi(k);
            tb = [cos(ph); sin(ph)];          % body x-axis (toward rotor 2)
            nb = [-sin(ph); cos(ph)];         % body up-axis (thrust direction)
            p1 = c - prm.l * tb;
            p2 = c + prm.l * tb;
            set(h(ii).body, 'XData', [p1(1) p2(1)], 'YData', [p1(2) p2(2)]);
            set(h(ii).motors, 'XData', [p1(1) p2(1)], 'YData', [p1(2) p2(2)]);
            set(h(ii).cm, 'XData', c(1), 'YData', c(2));
            pm = [p1, p2];
            fr = [Vk.f1(k), Vk.f2(k)];
            for jj = 1:2
                pr = pm(:, jj) + 0.05 * nb;
                rb = [pr - 0.35 * prm.l * tb, pr + 0.35 * prm.l * tb];
                set(h(ii).rotor(jj), 'XData', rb(1, :), 'YData', rb(2, :));
                L = 0.6 * prm.l * max(fr(jj), 0);
                tip = pr + (L + 0.02) * nb;
                pBase = pr + 0.02 * nb;
                hl = min(0.05, 0.4 * L);
                set(h(ii).thrust(jj), 'XData', [pBase(1) tip(1)], 'YData', [pBase(2) tip(2)]);
                hv = [tip, tip - hl * nb + 0.5 * hl * tb, tip - hl * nb - 0.5 * hl * tb];
                set(h(ii).head(jj), 'XData', hv(1, :).', 'YData', hv(2, :).');
            end
            kTrail = find(tg >= tg(k) - opt.Trail, 1, 'first');
            set(h(ii).path, 'XData', Vk.x(kTrail:k), 'YData', Vk.y(kTrail:k));
            if ~isempty(h(ii).ref)
                set(h(ii).ref, 'XData', Vk.xr(k), 'YData', Vk.yr(k));
            end
            phiBad = abs(ph) > prm.phiMax;
            if phiBad
                set(h(ii).body, 'Color', colBad);
            else
                set(h(ii).body, 'Color', colV(ii, :));
            end
            if twoVeh
                set(h(ii).label, 'Position', [c(1), c(2) + 0.18, 0]);
                tag = sprintf('veh %d: ', ii);
            else
                tag = '';
            end

            % HUD
            set(hd(ii).x, 'String', withRef('x  ', Vk.x(k), Vk.xr, k, '%6.2f m'));
            set(hd(ii).y, 'String', withRef('y  ', Vk.y(k), Vk.yr, k, '%6.2f m'));
            set(hd(ii).phi, 'String', withRef('phi', ph * 180 / pi, Vk.phr * 180 / pi, k, ...
                                              '%6.1f deg'), 'Color', pick(phiBad, colBad, [0 0 0]));
            if ~isempty(hd(ii).w)
                set(hd(ii).w, 'String', withRef('w  ', Vk.w(k), Vk.wr, k, '%6.2f m/s'));
            end
            vv = [Vk.v1(k), Vk.v2(k)];
            ll = [Vk.lim1(k), Vk.lim2(k)];
            for jj = 1:2
                frac = min(max(vv(jj) / VmaxT(k), 0), 1);
                xr = 0.12 + 0.60 * frac;
                set(hd(ii).bar(jj), 'XData', [0.12; xr; xr; 0.12], ...
                    'FaceColor', pick(ll(jj), colBad, colV(ii, :)));
                set(hd(ii).val(jj), 'String', sprintf('%5.2f V', vv(jj)));
            end
            if phiBad
                status{end + 1} = sprintf('%s|phi| > %.0f deg', tag, prm.phiMax * 180 / pi); %#ok<AGROW>
            end
            if any(ll)
                status{end + 1} = sprintf('%svoltage limited', tag); %#ok<AGROW>
            end
            if Vk.y(k) <= 0
                status{end + 1} = sprintf('%sground contact', tag); %#ok<AGROW>
            end
        end

        if twoVeh
            th = R.thetaL(k);
            pmid = [R.xL(k); R.yL(k)];
            e = [cos(th); sin(th)];
            pa = pmid - prm.D / 2 * e;
            pb = pmid + prm.D / 2 * e;
            set(hBar, 'XData', [pa(1) pb(1)], 'YData', [pa(2) pb(2)]);
            set(hRope(1), 'XData', [veh(1).x(k) pa(1)], 'YData', [veh(1).y(k) pa(2)]);
            set(hRope(2), 'XData', [veh(2).x(k) pb(1)], 'YData', [veh(2).y(k) pb(2)]);
            gap = veh(2).x(k) - veh(1).x(k);
            eD = gap - prm.D;
            thBad = abs(th) > prm.thetaCoordMax;
            eBad = abs(eD) > prm.sepTol;
            gBad = gap < prm.gapMin;
            set(hBar, 'Color', pick(thBad || eBad || gBad, colBad, [0.30 0.30 0.30]));
            set(hc.theta, 'String', sprintf('theta_coord %6.2f deg', th * 180 / pi), ...
                'Color', pick(thBad, colBad, [0 0 0]));
            set(hc.eD, 'String', sprintf('e_D         %6.3f m', eD), 'Color', pick(eBad, colBad, [0 0 0]));
            set(hc.gap, 'String', sprintf('gap x2-x1   %6.3f m', gap), 'Color', pick(gBad, colBad, [0 0 0]));
            if isfield(R, 'alpha')
                set(hc.alpha, 'String', sprintf('load alpha  %6.2f', R.alpha(k)));
            end
            if thBad, status{end + 1} = '|theta_coord| over limit'; end
            if eBad,  status{end + 1} = '|e_D| over tolerance'; end
            if gBad,  status{end + 1} = 'vehicles too close'; end
        end
        set(hudTime, 'String', sprintf('t = %7.2f s', tg(k)));
        set(hudStatus, 'String', strjoin(status, sprintf('\n')));
        set(hTitle, 'String', baseTitle);
    end

% --------------------------------------------------------------- outputs
drawFrame(1);
drawnow;

for s = 1:numel(opt.Snapshots)
    [~, k] = min(abs(tg - opt.Snapshots(s)));
    drawFrame(k);
    drawnow;
    fname = sprintf('%s_t%s.png', opt.SnapshotPrefix, strrep(sprintf('%.2f', tg(k)), '.', 'p'));
    print(fig, fname, '-dpng', '-r150');
end

if ~isempty(opt.Video)
    if isOct
        error('animator:video', 'Video export uses VideoWriter and needs MATLAB.');
    end
    vw = VideoWriter(opt.Video, 'MPEG-4');
    vw.FrameRate = opt.FPS;
    open(vw);
    try
        for k = 1:N
            if ~ishandle(fig), break; end
            drawFrame(k);
            drawnow;
            writeVideo(vw, getframe(fig));
        end
    catch err
        close(vw);
        rethrow(err);
    end
    close(vw);
elseif opt.Play
    setappdata(fig, 'animState', 'run');
    set(fig, 'KeyPressFcn', @onKey);
    k = 1; kBase = 1; tBase = tic;
    while k <= N
        if ~ishandle(fig), break; end
        state = getappdata(fig, 'animState');
        if strcmp(state, 'quit')
            break;
        elseif strcmp(state, 'pause')
            pause(0.05);
            kBase = k; tBase = tic;
            continue;
        end
        drawFrame(k);
        if isOct
            drawnow;
        else
            drawnow limitrate;
        end
        lag = (k - kBase) / opt.FPS - toc(tBase);
        if lag > 0
            pause(lag);
        end
        k = k + 1;
    end
    if ishandle(fig)
        drawnow;
    end
end

if nargout > 0
    varargout{1} = fig;
end
end

% =================================================================== helpers
function onKey(src, evt)
switch lower(evt.Key)
    case 'space'
        if strcmp(getappdata(src, 'animState'), 'pause')
            setappdata(src, 'animState', 'run');
        else
            setappdata(src, 'animState', 'pause');
        end
    case {'q', 'escape'}
        setappdata(src, 'animState', 'quit');
end
end

function opt = parseOptions(varargin)
p = inputParser;
p.FunctionName = 'animator';
p.addParameter('Speed', 1, @(v) isnumeric(v) && isscalar(v) && v > 0);
p.addParameter('FPS', 30, @(v) isnumeric(v) && isscalar(v) && v > 0);
p.addParameter('TimeRange', [], @(v) isempty(v) || (isnumeric(v) && numel(v) == 2));
p.addParameter('Trail', Inf, @(v) isnumeric(v) && isscalar(v) && v > 0);
p.addParameter('Title', '', @(v) ischar(v) || isstring(v));
p.addParameter('Play', true, @(v) islogical(v) || isnumeric(v));
p.addParameter('Snapshots', [], @isnumeric);
p.addParameter('SnapshotPrefix', 'animator', @(v) ischar(v) || isstring(v));
p.addParameter('Video', '', @(v) ischar(v) || isstring(v));
p.parse(varargin{:});
opt = p.Results;
opt.Title = char(opt.Title);
opt.SnapshotPrefix = char(opt.SnapshotPrefix);
opt.Video = char(opt.Video);
opt.Play = logical(opt.Play);
end

function prm = animatorParameters(P)
need = {'l', 'D', 'Vmax'};
for i = 1:numel(need)
    if ~isfield(P, need{i})
        error('animator:P', 'P.%s is missing. Use P = teamParameters(teamNumber).', need{i});
    end
end
prm.l = P.l;
prm.D = P.D;
prm.Vmax = P.Vmax;
prm.omega0 = fieldOr(P, 'omega0', NaN);
prm.v0 = fieldOr(P, 'v0', NaN);
prm.phiMax = fieldOr(P, 'phiMax', 25 * pi / 180);
prm.thetaCoordMax = fieldOr(P, 'thetaCoordMax', 5 * pi / 180);
prm.sepTol = fieldOr(P, 'sepTol', 0.25);
prm.gapMin = fieldOr(P, 'gapMin', 2 * P.l + 0.2);
end

function v = fieldOr(S, name, default)
if isfield(S, name)
    v = S.(name);
else
    v = default;
end
end

function ds = resolveSource(src)
if isa(src, 'Simulink.SimulationData.SimulationOutput')
    try
        ds = src.get('logsout');
    catch
        ds = [];
    end
    if isempty(ds)
        error('animator:logsout', ['simOut has no logsout. Enable signal logging and ', ...
            '"Single simulation output" in the model configuration.']);
    end
elseif isstruct(src) && isscalar(src) && isfield(src, 'logsout')
    ds = src.logsout;
else
    ds = src;
end
if ~(isa(ds, 'Simulink.SimulationData.Dataset') || isstruct(ds))
    error('animator:source', 'Pass simOut, simOut.logsout, or a struct of logged signals.');
end
end

function names = signalNames(ds)
if isstruct(ds)
    names = fieldnames(ds).';
    return;
end
try
    names = ds.getElementNames();
catch
    names = cell(1, ds.numElements);
    for i = 1:ds.numElements
        names{i} = ds.getElement(i).Name;
    end
end
names = cellstr(names);
names = names(:).';
end

function [t, v] = readSignal(ds, name)
if isstruct(ds)
    item = ds.(name);
else
    item = ds.get(name);
    if isa(item, 'Simulink.SimulationData.Dataset')
        error('animator:duplicate', 'More than one logged signal is named ''%s''.', name);
    end
    if ~isa(item, 'timeseries')
        item = item.Values;
    end
end
if isa(item, 'timeseries')
    t = item.Time; v = item.Data;
elseif isstruct(item) && isfield(item, 'Time') && isfield(item, 'Data')
    t = item.Time; v = item.Data;
elseif isnumeric(item) && ismatrix(item) && size(item, 2) == 2
    t = item(:, 1); v = item(:, 2);
else
    error('animator:format', ['Signal ''%s'' must be a timeseries, a struct with Time ', ...
        'and Data, or an N-by-2 array [t value].'], name);
end
t = double(t(:));
v = double(squeeze(v));
if numel(v) ~= numel(t)
    error('animator:scalar', 'Signal ''%s'' must be a scalar signal (one value per time step).', name);
end
v = v(:);
ok = isfinite(t);
t = t(ok); v = v(ok);
[t, iu] = unique(t, 'last');
v = v(iu);
if isempty(t)
    error('animator:empty', 'Signal ''%s'' is empty.', name);
end
end

function y = resampleSignal(s, tg, method)
if numel(s.t) == 1
    y = s.v * ones(size(tg));
    return;
end
tq = min(max(tg, s.t(1)), s.t(end));
y = interp1(s.t, s.v, tq, method);
end

function y = optionalSignal(R, name)
if isfield(R, name)
    y = R.(name);
else
    y = [];
end
end

function f = limitedFlag(R, base, s, applied)
cmd = [base '_cmd' s];
lim = [base '_lim' s];
f = false(size(applied));
if ~isfield(R, cmd)
    return;
end
if isfield(R, lim)
    f = abs(R.(lim) - R.(cmd)) > 1e-2;
else
    f = abs(applied - R.(cmd)) > 1e-2;
end
end

function s = withRef(label, val, ref, k, fmt)
s = sprintf(['%s ' fmt], label, val);
if ~isempty(ref)
    s = sprintf(['%s   ref ' strtok(fmt, ' ')], s, ref(k));
end
end

function c = pick(cond, a, b)
if cond
    c = a;
else
    c = b;
end
end

function P = defaultParameters()
if exist('teamParameters', 'file') == 2
    P = teamParameters(99);
else
    P = struct('teamNumber', 99, 'l', 0.2024, 'D', 1.2, 'hc', 0.6, 'Vmax', 12, ...
               'omega0', 616.69, 'v0', 8.0972, 'phiMax', 25 * pi / 180, ...
               'thetaCoordMax', 5 * pi / 180, 'sepTol', 0.25, 'gapMin', 2 * 0.2024 + 0.2);
end
end

function S = demoData(P, two)
% Synthetic signals with the logged names (no controller): the vehicle traces
% a smooth figure eight, tilting with its horizontal acceleration.
t = (0:0.01:20).';
xc = 0.8 * sin(2 * pi * t / 10);
yc = 1.4 + 0.4 * sin(4 * pi * t / 10);
ax = -0.8 * (2 * pi / 10)^2 * sin(2 * pi * t / 10);
phi = -ax / 9.81;
dv = 0.4 * sin(4 * pi * t / 10 + 0.5);
mk = @(v) [t, v];
one = struct('x', mk(xc), 'y', mk(yc), 'phi', mk(phi), ...
             'v1', mk(P.v0 + dv - 0.3 * phi), 'v2', mk(P.v0 + dv + 0.3 * phi), ...
             'omega1', mk(P.omega0 * (1 + 0.05 * dv)), 'omega2', mk(P.omega0 * (1 + 0.05 * dv)), ...
             'x_ref', mk(xc), 'y_ref', mk(yc));
one.v1_cmd = one.v1;
one.v2_cmd = one.v2;
if ~two
    S = one;
    return;
end
S = struct();
fn = fieldnames(one);
off = [-P.D / 2, P.D / 2];
for i = 1:2
    for j = 1:numel(fn)
        val = one.(fn{j});
        if any(strcmp(fn{j}, {'x', 'x_ref'}))
            val(:, 2) = val(:, 2) + off(i);
        end
        if any(strcmp(fn{j}, {'y'})) && i == 2
            val(:, 2) = val(:, 2) + 0.03 * sin(2 * pi * t / 5);
        end
        S.(sprintf('%s_%d', fn{j}, i)) = val;
    end
end
x1 = S.x_1(:, 2); x2 = S.x_2(:, 2); y1 = S.y_1(:, 2); y2 = S.y_2(:, 2);
th = atan2(y2 - y1, x2 - x1);
S.xL = mk((x1 + x2) / 2);
S.yL = mk((y1 + y2) / 2 - P.hc);
S.thetaL = mk(th);
S.alpha = mk(min(max(t - 4, 0), 1));
S.xc_ref = mk(xc);
S.yc_ref = mk(yc);
end
