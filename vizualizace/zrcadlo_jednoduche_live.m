function f = zrcadlo_jednoduche_live(varargin)
%ZRCADLO_JEDNODUCHE_LIVE  Lehké živé 3D zrcadlení robota (okno MATLABu, kvádry + válec).
%
%   zrcadlo_jednoduche_live                 % sleduje běžící scara_hw_2m (External mode)
%   zrcadlo_jednoduche_live('Source', 'scara_hw_2m_test')  % jiný model (text v názvu běhu)
%   zrcadlo_jednoduche_live('Run', runObj)  % přehraje uložený běh v reálném čase (test bez desky)
%   zrcadlo_jednoduche_live('Rate', 20, 'Trail', 5, 'Ghost', true)
%                                           % obnova [Hz], stopa hrotu [s], průhledné žádané rameno
%   f = zrcadlo_jednoduche_live(...)        % handle okna; zavřením okna zrcadlení skončí
%
%   Tvary: stojan, konzole, rameno 1, rameno 2 = kvádry, fixa = válec. Rozměry se
%   počítají při startu z dílů CAD (cad/parts/*.step + parts.csv) jako obalové
%   kvádry (bounding box) v soustavě daného ramene -> po novém exportu CAD sedí samy.
%   Konzole = jen její horní trámec (body nad z_konzole). Souřadnice: počátek v ose
%   kloubu 1 na rovině papíru, z nahoru [m]. Úhly: q = kin_dir*theta + kin_off (constants.m).
%   Na rozdíl od zrcadlo_live (CAD v Mechanics Explorer) nespouští žádnou simulaci.
% -------------------------------------------------------------------------
o = struct('Source', 'scara_hw_2m', 'Run', [], 'Rate', 20, 'Trail', 5, 'Ghost', true);
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
here = fileparts(fileparts(mfilename('fullpath')));   % kořen projektu (skript je v podsložce)
cd(here);
if ~evalin('base', 'exist(''scara_kin'', ''var'')'), evalin('base', 'run(''constants.m'')'); end
kin = evalin('base', 'scara_kin');
G = geometry(fullfile(here, 'cad', 'parts'));

% ---- scéna ----
f = figure('Name', 'zrcadlo_jednoduche_live – SCARA', 'Color', 'w', 'Position', [100 100 950 720]);
ax = axes(f); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); view(ax, -35, 25);
R = G.L1 + G.L2 + 0.03;
axis(ax, [min(G.stand(1, 1), -R) R -R R 0 G.konz(2, 3) + 0.02]);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
camlight(ax, 'headlight'); lighting(ax, 'gouraud');
thc = linspace(0, 2 * pi, 200);
plot3(ax, (G.L1 + G.L2) * cos(thc), (G.L1 + G.L2) * sin(thc), 0 * thc, ':', 'Color', [0.6 0.6 0.6]);
box3(ax, [], G.stand, [0.55 0.55 0.6], 1);          % stojan
box3(ax, [], G.konz, [0.2 0.45 0.85], 1);           % konzole
[T1, T2] = arm(ax, G, 1);                           % skutečné rameno
if o.Ghost, [Q1, Q2] = arm(ax, G, 0.15); end        % žádané (ghost)
trail = animatedline(ax, 'Color', [0.9 0.1 0.1], 'LineWidth', 1.5, ...
    'MaximumNumPoints', max(10, round(o.Trail * o.Rate)));
txt = title(ax, 'waiting for data ...');
pose(T1, T2, [0 0]); if o.Ghost, pose(Q1, Q2, [0 0]); end

if isempty(o.Run)
    src = o.Source; getRun = @() latest_run(src); mode = 'live';
else
    getRun = @() o.Run; mode = 'replay';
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
            if o.Ghost
                g = last_values(r, {'r', 'r_2'}, mode, toc(t_start));
                if ~any(isnan(g)), pose(Q1, Q2, g); end
            end
            [x, y] = scara_fk(a(1), a(2), kin);
            addpoints(trail, x, y, G.tip_z);
            txt.String = sprintf('%s  t = %.1f s   theta = [%7.1f %7.1f] deg   tip = (%6.1f, %6.1f) mm', ...
                mode, t_now, a, 1e3 * x, 1e3 * y);
            drawnow limitrate
        catch
        end
    end

    function pose(H1, H2, a)
        q1 = kin.dir(1) * a(1) + kin.off(1); q2 = kin.dir(2) * a(2) + kin.off(2);
        H1.Matrix = makehgtform('zrotate', deg2rad(q1));
        H2.Matrix = makehgtform('translate', [G.L1 0 0], 'zrotate', deg2rad(q2));
    end
end

% ================= geometrie z dílů CAD =================
function G = geometry(pdir)
% obalové kvádry dílů v soustavách: svět (stojan, konzole), rameno 1, rameno 2 [m]
C = readtable(fullfile(pdir, 'parts.csv'), 'TextType', 'char');
Tof = @(nm) [reshape(C{strcmp(C.instance, nm), 3:14}, 4, 3)'; 0 0 0 1];
T1 = Tof('naboj_1'); T2 = Tof('naboj_2'); Tf = Tof('Fixa_1');
P1 = T1(1:3, 4); P2 = T2(1:3, 4); tip = Tf * [0; 0; -2; 1];     % [mm]
q1c = atan2d(P2(2) - P1(2), P2(1) - P1(1));
q2c = atan2d(tip(2) - P2(2), tip(1) - P2(1)) - q1c;
G.L1 = 1e-3 * hypot(P2(1) - P1(1), P2(2) - P1(2));
G.L2 = 1e-3 * hypot(tip(1) - P2(1), tip(2) - P2(2));
toW = @(p) p - [P1(1:2)' 0];                        % svět: počátek v ose kloubu 1, z beze změny
toL1 = @(p) rot(toW(p), -q1c);
toL2 = @(p) rot(p - [P2(1:2)' 0], -(q1c + q2c));
G.stand = 1e-3 * bb(toW(pts(pdir, 'stojan_1', Tof)));
K = toW(pts(pdir, 'rameno0_1', Tof));
z_konzole = P1(3) + 10;                             % horní trámec konzole (nad nábojem kloubu 1)
G.konz = 1e-3 * bb(K(K(:, 3) >= z_konzole, :));
G.arm1 = 1e-3 * bb(toL1(pts(pdir, 'rameno1_1', Tof)));
G.arm2 = 1e-3 * bb(toL2(pts(pdir, 'rameno2_1', Tof)));   % v soustavě ramene 2 (počátek v ose kloubu 2)
F = toL2(pts(pdir, 'Fixa_1', Tof));
G.pen_r = 1e-3 * max(max(F(:, 1:2)) - min(F(:, 1:2))) / 2;   % poloměr fixy (bez toolboxu „range“)
G.pen_z = 1e-3 * [min(F(:, 3)) max(F(:, 3))];
G.tip_z = 1e-3 * tip(3);
end

function P = pts(pdir, nm, Tof)
% body geometrie dílu (CARTESIAN_POINT) v souřadnicích sestavy [mm]
txt = fileread(fullfile(pdir, [nm '.step']));
tok = regexp(txt, 'CARTESIAN_POINT\s*\(\s*''[^'']*''\s*,\s*\(([^\)]*)\)', 'tokens');
P = cell2mat(cellfun(@(c) sscanf(strrep(c{1}, ',', ' '), '%f')', tok, 'UniformOutput', false)');
P = (Tof(nm) * [P ones(size(P, 1), 1)]')';
P = P(:, 1:3);
end

function q = rot(p, a)
q = [p(:, 1) * cosd(a) - p(:, 2) * sind(a), p(:, 1) * sind(a) + p(:, 2) * cosd(a), p(:, 3)];
end

function b = bb(p)
b = [min(p, [], 1); max(p, [], 1)];                % [min; max] obalový kvádr (bounding box)
end

% ================= kreslení =================
function [H1, H2] = arm(ax, G, alpha)
% H1 (kloub 1) -> rameno 1 -> H2 (kloub 2) -> rameno 2 + fixa
H1 = hgtransform(ax);
box3(ax, H1, G.arm1, [0.2 0.45 0.85], alpha);
H2 = hgtransform(H1);
box3(ax, H2, G.arm2, [0.95 0.55 0.15], alpha);
[xc, yc, zc] = cylinder(G.pen_r, 20);
surf(ax, xc + G.L2, yc, G.pen_z(1) + zc * diff(G.pen_z), 'Parent', H2, ...
    'FaceColor', [0.1 0.1 0.1], 'EdgeColor', 'none', 'FaceAlpha', alpha);
end

function box3(ax, parent, b, col, alpha)
% kvádr z obalového kvádru b = [min; max]
[X, Y, Z] = ndgrid(b(:, 1), b(:, 2), b(:, 3));
V = [X(:) Y(:) Z(:)];
F = [1 3 7 5; 2 4 8 6; 1 2 6 5; 3 4 8 7; 1 2 4 3; 5 6 8 7];
p = patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', col, 'EdgeColor', [0.2 0.2 0.2], ...
    'FaceAlpha', alpha, 'EdgeAlpha', alpha);
if ~isempty(parent), p.Parent = parent; end
end

% ================= data =================
function r = latest_run(src)
r = [];
ids = Simulink.sdi.getAllRunIDs;
for i = numel(ids):-1:1
    c = Simulink.sdi.getRun(ids(i));
    if contains(c.Name, src) && ~isempty(c.getSignalsByName('theta')), r = c; return; end
end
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
