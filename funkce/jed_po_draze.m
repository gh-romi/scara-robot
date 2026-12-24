function [ok, info] = jed_po_draze(P, varargin)
%JED_PO_DRAZE  Pohyb špičky po zadané dráze (lomená čára / křivka z bodů) stálou rychlostí.
%
%   jed_po_draze(P)                      % P = [x; y] (2 x N) body dráhy [m]; robot už stojí
%                                        % na P(:,1) (jinak použij 'From', true)
%   jed_po_draze(P, 'From', true)        % nejdřív jed_na_bod na začátek dráhy
%   jed_po_draze(P, 'Speed', 0.02)       % rychlost špičky [m/s] (výchozí 0.02)
%   jed_po_draze(P, 'DryRun', true)      % jen spočítá a vypíše plán, nic neposílá na desku
%   [ok, info] = jed_po_draze(...)       % info: plán (S, P, TH), čas, updaty, odchylka,
%                                        % naměřená dráha info.meas = [x y] [m]
%
%   Obecná verze jed_primo pro libovolný tvar (kružnice, oblouky, ...). Dráha se
%   převzorkuje po 'Step' [m] délky, v každém bodě IK (scara_ik, úhly nejbližší
%   předchozímu bodu -> stejný loket a otáčka M2, limity kloubů z scara_kin). Celý plán se
%   zkontroluje ještě před pohybem (dosah, limity, skoky kloubů = singularita, rychlost
%   kloubů). Pak se po updatech posílají REF, REF_2 podle lichoběžníkového profilu
%   rychlosti po délce dráhy (s); REF je bod, kde má špička být, až se update projeví.
%   Předpoklady jako u jed_primo: External mode (Connect + Run), REF_SRC = REF_SRC_2 = 0,
%   MODE = MODE_2 = 4, enable = enable_2 = 1.
%
%   Volby (výchozí): Speed 0.02 m/s, Accel 0.2 m/s^2, Step 0.002 m, MaxGap 3e-3 m,
%   MaxRate 90 deg/s, MaxJump 15 deg, From false, DryRun false, Wait true,
%   Timeout 10 s, Tol 0.5 deg, Model 'scara_hw_2m', Label 'path'.
% -------------------------------------------------------------------------
o = struct('Speed', 0.02, 'Accel', 0.2, 'Step', 0.002, 'MaxGap', 3e-3, ...
    'MaxRate', 90, 'MaxJump', 15, 'From', false, 'DryRun', false, ...
    'Wait', true, 'Timeout', 10, 'Tol', 0.5, 'Model', 'scara_hw_2m', 'Label', 'path');
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
m = o.Model;
ok = false;
info = struct();
if ~evalin('base', 'exist(''scara_kin'', ''var'')'), evalin('base', 'run(''constants.m'')'); end
kin = evalin('base', 'scara_kin');
assert(size(P, 1) == 2 && size(P, 2) >= 2, 'jed_po_draze: P must be 2 x N points [x; y]');

% --- převzorkování dráhy po délce -----------------------------------------
seg = hypot(diff(P(1, :)), diff(P(2, :)));
keep = [true, seg > 1e-9];                         % bez opakovaných bodů
P = P(:, keep);
Sraw = [0, cumsum(hypot(diff(P(1, :)), diff(P(2, :))))];
L = Sraw(end);
assert(L >= 1e-3, 'jed_po_draze: path shorter than 1 mm');
N = max(2, ceil(L / o.Step) + 1);
S = linspace(0, L, N);
Pr = [interp1(Sraw, P(1, :), S); interp1(Sraw, P(2, :), S)];

% --- kontrola desky, přesun na začátek -----------------------------------
if ~o.DryRun
    st = '';
    if bdIsLoaded(m), st = get_param(m, 'SimulationStatus'); end
    assert(strcmp(st, 'external') || strcmp(st, 'running'), ...
        'jed_po_draze: %s is not running in External mode (Connect + Run first)', m);
    src = [base_or('REF_SRC', 0) base_or('REF_SRC_2', 0)];
    if any(src ~= 0)
        warning('jed_po_draze:refsrc', 'REF_SRC = %g, REF_SRC_2 = %g -> board follows the test signal, not REF', src);
    end
    if o.From
        [~, okf] = jed_na_bod(Pr(1, 1), Pr(2, 1), 'Wait', true, 'Model', m, ...
            'Timeout', o.Timeout, 'Tol', o.Tol);
        if ~okf, return; end
    end
end

% --- výchozí úhly (volí loket a otáčku M2): změřené, jinak poslední REF ----
th0 = measured_angles(m);
if any(isnan(th0)), th0 = [base_or('REF', 0) base_or('REF_2', 0)]; end
if ~o.DryRun
    [xa, ya] = scara_fk(th0(1), th0(2), kin);
    if hypot(xa - Pr(1, 1), ya - Pr(2, 1)) > 3e-3
        warning('jed_po_draze:start', ['tip is %.1f mm from the path start -- the first ' ...
            'update will jump there (use ''From'', true)'], 1e3 * hypot(xa - Pr(1, 1), ya - Pr(2, 1)));
    end
end

% --- plán: IK ve všech bodech, ještě před pohybem --------------------------
TH = zeros(N, 2);
prev = th0;
for i = 1:N
    [t1, t2, oki, msg] = scara_ik(Pr(1, i), Pr(2, i), kin, prev);
    if ~oki
        fprintf(2, 'jed_po_draze: %.0f mm along the %s (%.1f, %.1f) mm: %s\n', ...
            1e3 * S(i), o.Label, 1e3 * Pr(1, i), 1e3 * Pr(2, i), msg);
        return
    end
    TH(i, :) = [t1 t2];
    prev = TH(i, :);
end
dTH = abs(diff(TH, 1, 1));
if max(dTH(:)) > o.MaxJump
    [~, ij] = max(max(dTH, [], 2));
    fprintf(2, ['jed_po_draze: joint jump %.0f deg at (%.1f, %.1f) mm -> the %s passes near a ' ...
        'singularity (arm extended/folded), a joint limit or changes elbow, not moving\n'], ...
        max(dTH(:)), 1e3 * Pr(1, ij), 1e3 * Pr(2, ij), o.Label);
    return
end

% --- rychlost: limit kloubů, limit podle délky updatu ---------------------
rate = max(dTH, [], 1) / (L / (N - 1));            % deg/m, největší sklon každého kloubu
v = min(o.Speed, o.MaxRate / max(max(rate), eps));
if v < o.Speed
    warning('jed_po_draze:rate', 'speed reduced %.0f -> %.0f mm/s (joint rate limit %.0f deg/s)', ...
        1e3 * o.Speed, 1e3 * v, o.MaxRate);
end
du = NaN;
if ~o.DryRun
    tu = tic;
    set_param(m, 'SimulationCommand', 'update');   % změření doby updatu (REF se nemění)
    du = toc(tu);
    vgap = o.MaxGap / max(du, 1e-3);
    if v > vgap
        warning('jed_po_draze:gap', ['speed reduced %.0f -> %.0f mm/s (update takes %.0f ms, ' ...
            'MaxGap = %.1f mm)'], 1e3 * v, 1e3 * vgap, 1e3 * du, 1e3 * o.MaxGap);
        v = vgap;
    end
end
a = o.Accel;
vp = min(v, sqrt(L * a));                          % špičková rychlost
ta = vp / a;
tc = (L - vp^2 / a) / vp;
T = 2 * ta + tc;
info = struct('S', S, 'P', Pr, 'TH', TH, 'L', L, 'T', T, 'v', vp);
fprintf('-> %s: L = %.1f mm, T = %.1f s, v = %.0f mm/s\n', o.Label, 1e3 * L, T, 1e3 * vp);
fprintf('   theta1 %.1f..%.1f deg, theta2 %.1f..%.1f deg, max joint rate %.0f deg/s\n', ...
    min(TH(:, 1)), max(TH(:, 1)), min(TH(:, 2)), max(TH(:, 2)), max(rate) * vp);
if o.DryRun
    ok = true;
    return
end

% --- posílání REF po updatech ---------------------------------------------
dus = zeros(0, 1);
tm = tic;
while true
    t = toc(tm) + du;                              % kde máme být, až se update projeví
    s = s_prof(t, L, vp, ta, tc, a);
    th = interp1(S, TH, s);
    assignin('base', 'REF', th(1));
    assignin('base', 'REF_2', th(2));
    tu = tic;
    set_param(m, 'SimulationCommand', 'update');
    d = toc(tu);
    dus(end + 1, 1) = d; %#ok<AGROW>
    du = 0.7 * du + 0.3 * d;
    if t >= T, break; end
end
ok = true;
info.nUpd = numel(dus);
info.tUpd = mean(dus);
info.gap = vp * mean(dus);
fprintf('   %d updates, mean %.0f ms -> %.1f mm of travel per update\n', ...
    info.nUpd, 1e3 * info.tUpd, 1e3 * info.gap);
if info.gap > 1.5 * o.MaxGap
    warning('jed_po_draze:gap', 'updates were slower than measured at start; lower Speed');
end

% --- dojetí a vyhodnocení -------------------------------------------------
if o.Wait
    tw = tic;
    while toc(tw) < o.Timeout
        pause(0.2);
        am = measured_angles(m);
        if all(abs(am - TH(end, :)) < o.Tol), break; end
    end
    am = measured_angles(m);
    [xa, ya] = scara_fk(am(1), am(2), kin);
    info.endErr = hypot(xa - Pr(1, end), ya - Pr(2, end));
    [info.errMax, info.errRms, info.meas] = path_error(kin, Pr, T + toc(tw) + 1, m);
    fprintf('   arrived: end error %.2f mm; deviation from the %s max %.2f mm, rms %.2f mm\n', ...
        1e3 * info.endErr, o.Label, 1e3 * info.errMax, 1e3 * info.errRms);
end
end

function s = s_prof(t, L, vp, ta, tc, a)
% poloha po délce dráhy [m] v čase t: lichoběžníkový profil (trojúhelník, když tc = 0)
T = 2 * ta + tc;
if t <= 0
    s = 0;
elseif t < ta
    s = 0.5 * a * t^2;
elseif t < ta + tc
    s = 0.5 * a * ta^2 + vp * (t - ta);
elseif t < T
    s = L - 0.5 * a * (T - t)^2;
else
    s = L;
end
end

function [emax, erms, xy] = path_error(kin, Pr, tspan, m)
% odchylka naměřené dráhy špičky od zadané lomené čáry Pr (vzdálenost k nejbližšímu
% úseku); vyhodnotí posledních tspan sekund záznamu
emax = NaN; erms = NaN; xy = zeros(0, 2);
try
    r = posledni_beh(m);
    if isempty(r), return; end
    s1 = r.getSignalsByName('theta');
    s2 = r.getSignalsByName('theta_2');
    if isempty(s1) || isempty(s2), return; end
    tt = s1(1).Values.Time;
    th1 = double(s1(1).Values.Data(:));
    th2 = interp1(s2(1).Values.Time, double(s2(1).Values.Data(:)), tt, 'linear', 'extrap');
    idx = find(tt >= tt(end) - tspan);
    [xx, yy] = scara_fk(th1(idx), th2(idx), kin);
    xx = xx(:); yy = yy(:);
    xy = [xx yy];
    A = Pr(:, 1:end-1); B = Pr(:, 2:end); D = B - A;
    e = inf(numel(xx), 1);
    for j = 1:size(A, 2)
        u = ((xx - A(1, j)) * D(1, j) + (yy - A(2, j)) * D(2, j)) / max(D(:, j)' * D(:, j), eps);
        u = min(max(u, 0), 1);
        e = min(e, hypot(xx - (A(1, j) + u * D(1, j)), yy - (A(2, j) + u * D(2, j))));
    end
    emax = max(e);
    erms = sqrt(mean(e .^ 2));
catch
end
end

function a = measured_angles(m)
% poslední naměřené úhly z běžícího běhu modelu m v Data Inspectoru (NaN, když nejsou)
a = [NaN NaN];
r = posledni_beh(m);
if isempty(r), return; end
nm = {'theta', 'theta_2'};
for k = 1:2
    s = r.getSignalsByName(nm{k});
    if ~isempty(s) && ~isempty(s(1).Values.Data), a(k) = double(s(1).Values.Data(end)); end
end
end

function v = base_or(name, def)
% hodnota proměnné z pracovního prostoru base, jinak výchozí (default)
if evalin('base', sprintf('exist(''%s'', ''var'')', name)), v = evalin('base', name); else, v = def; end
end
