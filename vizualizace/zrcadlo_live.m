function f = zrcadlo_live(varargin)
%ZRCADLO_LIVE  Živé 3D zrcadlení robota: úhly z běžící desky (External mode) -> 3D model.
%
%   zrcadlo_live                  % CAD model (scara_mb_cad) v Mechanics Explorer, data
%                                 % z běžícího scara_hw_2m; běží, dokud ho nezastavíš
%   zrcadlo_live('stop')          % zastaví zrcadlení (nebo Stop v Simulinku)
%   zrcadlo_live('Source', 'scara_hw_2m_test')  % sleduje běh jiného modelu (text v názvu běhu)
%   zrcadlo_live('View', 'schema')% lehké okno MATLABu: kvádry + stopa hrotu + žádané rameno
%   zrcadlo_live('View', 'schema', 'Run', runObj)  % schéma: přehraje uložený běh (test bez desky)
%
%   Postup (CAD): 1) scara_hw_2m: Connect + Run, 2) zrcadlo_live. Model scara_mb_cad
%   běží v reálném čase (pacing) s MB_LIVE = 1: blok „live angles“ volá každých 50 ms
%   zrcadlo_cteni.m, které čte poslední theta, theta_2 z běžícího běhu v Data Inspectoru.
%   Zpoždění ~0,1–0,5 s (streamování přes sériovou linku + vyhlazení 50 ms).
%   Konvence úhlů a rozměry: constants.m (scara_kin, kin_dir_*, kin_off_*).
% -------------------------------------------------------------------------
m = 'scara_mb_cad';
if nargin == 1 && strcmpi(varargin{1}, 'stop')
    if bdIsLoaded(m) && ~strcmp(get_param(m, 'SimulationStatus'), 'stopped')
        set_param(m, 'SimulationCommand', 'stop');
    end
    if bdIsLoaded(m), restore(m); end
    fprintf('live mirror stopped\n');
    return
end
o = struct('View', 'cad', 'Source', 'scara_hw_2m', 'Run', [], 'Rate', 20, 'Trail', 5);
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
here = fileparts(fileparts(mfilename('fullpath')));   % kořen projektu (skript je v podsložce)
cd(here);
if ~evalin('base', 'exist(''scara_kin'', ''var'')'), evalin('base', 'run(''constants.m'')'); end
if strcmpi(o.View, 'schema')
    f = zrcadlo_schema(o);
    return
end

% ---- CAD model v Mechanics Explorer ----
f = [];
if ~bdIsLoaded(m), load_system(m); end
assert(strcmp(get_param(m, 'SimulationStatus'), 'stopped'), ...
    'zrcadlo_live: %s is already running (zrcadlo_live(''stop''))', m);
clear zrcadlo_cteni                          % nové hledání běhu, výchozí úhly 0
assignin('base', 'MB_LIVE', 1);
assignin('base', 'mb_tc', 0.05);             % vyhlazení kroků po 50 ms
assignin('base', 'mb_live_src', o.Source);
if ~evalin('base', 'exist(''mb_in'', ''var'')'), assignin('base', 'mb_in', [0 0 0]); end
set_param(m, 'SimMechanicsOpenEditorOnUpdate', 'on', 'StopTime', 'inf', ...
    'EnablePacing', 'on', 'PacingRate', '1', 'StopFcn', 'zrcadlo_live(''stop'')');
set_param(m, 'SimulationCommand', 'start');
fprintf(['live mirror running (%s -> %s in Mechanics Explorer).\n' ...
    'Stop: zrcadlo_live(''stop'') or Stop in Simulink.\n'], o.Source, m);
end

function restore(m)
% vrátí model do režimu přehrávání (stav, jak je uložený)
set_param(m, 'StopFcn', '');
set_param(m, 'StopTime', 'mb_in(end,1)', 'EnablePacing', 'off');
assignin('base', 'MB_LIVE', 0);
assignin('base', 'mb_tc', 0.005);
set_param(m, 'Dirty', 'off');
end

% ================= schéma: lehké okno MATLABu =================
function f = zrcadlo_schema(o)
P = struct();
for nm = {'scara_kin', 'L1', 'L2', 'w_arm', 'h_arm', 'd_mot', 'l_mot', 'base_xy', 'base_h'}
    P.(nm{1}) = evalin('base', nm{1});
end
kin = P.scara_kin;

f = figure('Name', 'zrcadlo_live – schéma SCARA', 'Color', 'w', 'Position', [100 100 900 700]);
ax = axes(f); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); view(ax, 35, 30);
R = P.L1 + P.L2 + 0.03;
axis(ax, [-R R -R R 0 P.base_h + 0.08]);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
camlight(ax, 'headlight'); lighting(ax, 'gouraud');
th_c = linspace(0, 2 * pi, 200);
plot3(ax, (P.L1 + P.L2) * cos(th_c), (P.L1 + P.L2) * sin(th_c), 0 * th_c + P.base_h, ':', 'Color', [0.6 0.6 0.6]);
box3(ax, [], [0 0 P.base_h / 2], [P.base_xy P.base_xy P.base_h], [0.35 0.35 0.4], 1);

[T1, T2, ztip] = arm(ax, P, 1, [0.2 0.45 0.85], [0.95 0.55 0.15]);
[G1, G2] = arm(ax, P, 0.15, [0.3 0.3 0.3], [0.3 0.3 0.3]);
trail = animatedline(ax, 'Color', [0.9 0.1 0.1], 'LineWidth', 1.5, 'MaximumNumPoints', ...
    max(10, round(o.Trail * o.Rate)));
txt = title(ax, 'waiting for data ...');

if isempty(o.Run)
    src = o.Source;
    getRun = @() latest_run(src);            % běžící běh desky
    mode = 'live';
else
    getRun = @() o.Run;
    mode = 'replay';
end
t_start = tic;
tm = timer('ExecutionMode', 'fixedSpacing', 'Period', round(1000 / o.Rate) / 1000, ...
    'BusyMode', 'drop', 'TimerFcn', @tick);
f.DeleteFcn = @(~, ~) stop_timer(tm);
start(tm);

    function tick(~, ~)
        if ~isvalid(f), return; end
        try
            r = getRun();
            if isempty(r), return; end
            [a, t_now] = last_values(r, {'theta', 'theta_2'}, mode, toc(t_start));
            if any(isnan(a)), return; end
            pose(T1, T2, a);
            g = last_values(r, {'r', 'r_2'}, mode, toc(t_start));
            if ~any(isnan(g)), pose(G1, G2, g); end
            [x, y] = scara_fk(a(1), a(2), kin);
            addpoints(trail, x, y, ztip);
            txt.String = sprintf('%s  t = %.1f s   theta = [%7.1f %7.1f] deg   tip = (%6.1f, %6.1f) mm', ...
                mode, t_now, a, 1e3 * x, 1e3 * y);
            drawnow limitrate
        catch
        end
    end

    function pose(H1, H2, a)
        q1 = kin.dir(1) * a(1) + kin.off(1); q2 = kin.dir(2) * a(2) + kin.off(2);
        H1.Matrix = makehgtform('translate', [0 0 P.base_h], 'zrotate', deg2rad(q1));
        H2.Matrix = makehgtform('translate', [P.L1 0 P.h_arm], 'zrotate', deg2rad(q2));
    end
end

function r = latest_run(src)
% nejnovější běh, jehož název obsahuje src a má signál theta
r = [];
ids = Simulink.sdi.getAllRunIDs;
for i = numel(ids):-1:1
    c = Simulink.sdi.getRun(ids(i));
    if contains(c.Name, src) && ~isempty(c.getSignalsByName('theta')), r = c; return; end
end
end

function [H1, H2, z_tip] = arm(ax, P, alpha, c1, c2)
% hierarchie: H1 (kloub 1) -> rameno 1 + motor M2 -> H2 (kloub 2) -> rameno 2 + špička
H1 = hgtransform(ax);
box3(ax, H1, [P.L1 / 2 0 P.h_arm / 2], [P.L1 + P.w_arm P.w_arm P.h_arm], c1, alpha);
[xc, yc, zc] = cylinder(P.d_mot / 2, 24);
surf(ax, xc + P.L1, yc, zc * P.l_mot - P.l_mot, 'Parent', H1, 'FaceColor', [0.75 0.75 0.75], ...
    'EdgeColor', 'none', 'FaceAlpha', alpha);
H2 = hgtransform(H1);
box3(ax, H2, [P.L2 / 2 0 P.h_arm / 2], [P.L2 + P.w_arm P.w_arm P.h_arm], c2, alpha);
[xs, ys, zs] = sphere(12);
surf(ax, 0.006 * xs + P.L2, 0.006 * ys, 0.006 * zs, 'Parent', H2, 'FaceColor', [0.9 0.1 0.1], ...
    'EdgeColor', 'none', 'FaceAlpha', alpha);
z_tip = P.base_h + P.h_arm;
end

function box3(ax, parent, c, d, col, alpha)
[X, Y, Z] = ndgrid([-1 1] / 2 * d(1), [-1 1] / 2 * d(2), [-1 1] / 2 * d(3));
V = [X(:) Y(:) Z(:)] + c;
F = [1 3 7 5; 2 4 8 6; 1 2 6 5; 3 4 8 7; 1 2 4 3; 5 6 8 7];
p = patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', col, 'EdgeColor', 'none', 'FaceAlpha', alpha);
if ~isempty(parent), p.Parent = parent; end
end

function [a, t_now] = last_values(r, names, mode, t_play)
a = [NaN NaN]; t_now = NaN;
for k = 1:2
    s = r.getSignalsByName(names{k});
    if isempty(s) || isempty(s(1).Values.Time), return; end
    v = s(1).Values; tt = v.Time - v.Time(1); d = double(v.Data(:));
    n = min(numel(tt), numel(d));
    if strcmp(mode, 'live')
        a(k) = d(n); t_now = tt(n);
    else
        i = find(tt(1:n) <= t_play, 1, 'last'); if isempty(i), i = 1; end
        a(k) = d(i); t_now = min(t_play, tt(n));
    end
end
end

function stop_timer(tm)
if isvalid(tm), stop(tm); delete(tm); end
end
