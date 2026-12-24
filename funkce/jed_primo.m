function [ok, info] = jed_primo(x, y, varargin)
%JED_PRIMO  Přímý (lineární) pohyb špičky z aktuální polohy do bodu [x, y].
%
%   jed_primo(0.20, 0.05)                 % úsečka z aktuální polohy do (x, y) [m]
%   jed_primo(0.20, 0.05, 'Speed', 0.02)  % rychlost špičky [m/s] (výchozí 0.03)
%   jed_primo(..., 'From', [0.10 0.00])   % nejdřív jed_na_bod na začátek, pak úsečka
%   jed_primo(..., 'DryRun', true)        % jen spočítá a vypíše plán, nic neposílá na desku
%   [ok, info] = jed_primo(...)           % info: plán (S, P, TH), čas, rychlost, updaty, chyba
%
%   Postup: úsečka se rozdělí na body po 'Step' [m]. Pro každý bod se spočítá IK (scara_ik)
%   se stejnou konfigurací lokte a bez skoků o 360 deg. Celý plán se zkontroluje ještě
%   před pohybem (dosah, skoky kloubů = singularita, limity, rychlost kloubů). Potom se
%   v čase posílají REF, REF_2 po updatech podle lichoběžníkového profilu rychlosti.
%   Každý REF je bod dráhy v čase, kdy se update projeví (odhad = délka předchozího updatu).
%   Předpoklady jsou stejné jako u jed_na_bod: model v External mode (Connect + Run),
%   REF_SRC = REF_SRC_2 = 0, polohový režim (MODE = MODE_2 = 4), enable = enable_2 = 1.
%
%   Pozor: přímost úsečky omezuje délka updatu. Mezi dvěma updaty jede špička
%   v * t_update a desku řídí jen kaskáda skokem na další REF. Proto se rychlost
%   sama omezí tak, aby posuv mezi updaty nebyl větší než 'MaxGap' [m].
%
%   Volby (výchozí): Speed 0.03 m/s, Accel 0.2 m/s^2, Step 0.002 m, MaxGap 3e-3 m,
%   MaxRate 90 deg/s (limit rychlosti kloubů), MaxJump 15 deg (skok mezi body = singularita),
%   Limits [th1min th1max; th2min th2max] v deg (výchozí žádné), From [x0 y0],
%   DryRun false, Wait true, Timeout 10 s, Tol 0.5 deg, Model 'scara_hw_2m'.
% -------------------------------------------------------------------------
o = struct('Speed', 0.03, 'Accel', 0.2, 'Step', 0.002, 'MaxGap', 3e-3, ...
    'MaxRate', 90, 'MaxJump', 15, 'Limits', [], 'From', [], 'DryRun', false, ...
    'Wait', true, 'Timeout', 10, 'Tol', 0.5, 'Model', 'scara_hw_2m');
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
m = o.Model;
ok = false;
info = struct();
kin = evalin('base', 'scara_kin');

% --- kontrola desky a přesun na začátek úsečky ----------------------------
if ~o.DryRun
    st = '';
    if bdIsLoaded(m), st = get_param(m, 'SimulationStatus'); end
    assert(strcmp(st, 'external') || strcmp(st, 'running'), ...
        'jed_primo: %s is not running in External mode (Connect + Run first)', m);
    src = [base_or('REF_SRC', 0) base_or('REF_SRC_2', 0)];
    if any(src ~= 0)
        warning('jed_primo:refsrc', 'REF_SRC = %g, REF_SRC_2 = %g -> board follows the test signal, not REF', src);
    end
    if ~isempty(o.From)
        [~, okf] = jed_na_bod(o.From(1), o.From(2), 'Wait', true, 'Model', m, ...
            'Timeout', o.Timeout, 'Tol', o.Tol);
        if ~okf, return; end
    end
end

% --- výchozí poloha: změřené úhly, jinak poslední REF ---------------------
th0 = measured_angles(m);
if any(isnan(th0)), th0 = [base_or('REF', 0) base_or('REF_2', 0)]; end
if o.DryRun && ~isempty(o.From)
    [t1, t2, okf, msg] = scara_ik(o.From(1), o.From(2), kin, th0);
    if ~okf
        fprintf(2, 'jed_primo: From: %s\n', msg);
        return
    end
    th0 = [t1 t2];
end
[x0, y0] = scara_fk(th0(1), th0(2), kin);
L = hypot(x - x0, y - y0);
if L < 1e-3
    if o.DryRun
        fprintf('jed_primo: segment shorter than 1 mm, nothing to do\n');
        ok = true;
    else
        [~, ok] = jed_na_bod(x, y, 'Wait', o.Wait, 'Model', m);
    end
    return
end

% --- plán: IK ve všech bodech úsečky, ještě před pohybem ------------------
N = max(2, ceil(L / o.Step) + 1);
S = linspace(0, L, N);
P = [x0 + (x - x0) * S / L; y0 + (y - y0) * S / L];
TH = zeros(N, 2);
prev = th0;
for i = 1:N
    [t1, t2, oki, msg] = scara_ik(P(1, i), P(2, i), kin, prev);
    if ~oki
        fprintf(2, 'jed_primo: %.0f mm from start (%.1f, %.1f) mm: %s\n', ...
            1e3 * S(i), 1e3 * P(1, i), 1e3 * P(2, i), msg);
        return
    end
    t = [t1 t2];
    t = prev + mod(t - prev + 180, 360) - 180;     % bez skoku o 360 deg
    TH(i, :) = t;
    prev = t;
end
dTH = abs(diff(TH, 1, 1));
if max(dTH(:)) > o.MaxJump
    fprintf(2, ['jed_primo: joint jump %.0f deg per %.1f mm -> line passes near a singularity ' ...
        '(arm extended/folded) or changes elbow, not moving\n'], max(dTH(:)), 1e3 * L / (N - 1));
    return
end
if ~isempty(o.Limits)
    lim = o.Limits;
    if any(TH(:, 1) < lim(1, 1) | TH(:, 1) > lim(1, 2) | ...
           TH(:, 2) < lim(2, 1) | TH(:, 2) > lim(2, 2))
        fprintf(2, 'jed_primo: path leaves the joint limits, not moving\n');
        return
    end
end

% --- rychlost: limit kloubů, limit podle délky updatu ---------------------
rate = max(dTH, [], 1) / (L / (N - 1));            % deg/m, největší sklon každého kloubu
v = min(o.Speed, o.MaxRate / max(rate));
if v < o.Speed
    warning('jed_primo:rate', 'speed reduced %.0f -> %.0f mm/s (joint rate limit %.0f deg/s)', ...
        1e3 * o.Speed, 1e3 * v, o.MaxRate);
end
du = NaN;
if ~o.DryRun
    tu = tic;
    set_param(m, 'SimulationCommand', 'update');   % změření doby updatu (REF se nemění)
    du = toc(tu);
    vgap = o.MaxGap / max(du, 1e-3);
    if v > vgap
        warning('jed_primo:gap', ['speed reduced %.0f -> %.0f mm/s (update takes %.0f ms, ' ...
            'MaxGap = %.1f mm)'], 1e3 * v, 1e3 * vgap, 1e3 * du, 1e3 * o.MaxGap);
        v = vgap;
    end
end
a = o.Accel;
vp = min(v, sqrt(L * a));                          % špičková rychlost (trojúhelník u krátké úsečky)
ta = vp / a;
tc = (L - vp^2 / a) / vp;                          % doba konstantní rychlosti
T = 2 * ta + tc;
info = struct('S', S, 'P', P, 'TH', TH, 'L', L, 'T', T, 'v', vp);
fprintf('-> line (%.1f, %.1f) -> (%.1f, %.1f) mm, L = %.1f mm, T = %.1f s, v = %.0f mm/s\n', ...
    1e3 * x0, 1e3 * y0, 1e3 * x, 1e3 * y, 1e3 * L, T, 1e3 * vp);
fprintf('   theta1 %.1f -> %.1f deg, theta2 %.1f -> %.1f deg, max joint rate %.0f deg/s\n', ...
    TH(1, 1), TH(end, 1), TH(1, 2), TH(end, 2), max(rate) * vp);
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
    warning('jed_primo:gap', ['updates were slower than measured at start; ' ...
        'lower Speed, or the line will be a polyline']);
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
    info.endErr = hypot(xa - x, ya - y);
    [info.errMax, info.errRms] = path_error(kin, x0, y0, x, y, T + toc(tw) + 1, m);
    fprintf('   arrived: tip error %.2f mm; deviation from the line max %.2f mm, rms %.2f mm\n', ...
        1e3 * info.endErr, 1e3 * info.errMax, 1e3 * info.errRms);
end
end

function s = s_prof(t, L, vp, ta, tc, a)
% poloha na úsečce [m] v čase t: lichoběžníkový profil rychlosti (trojúhelník, když tc = 0)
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

function [emax, erms] = path_error(kin, x0, y0, x1, y1, tspan, m)
% odchylka naměřené dráhy špičky od úsečky; vyhodnotí posledních tspan sekund záznamu
% (body v klidu na začátku a na konci leží na úsečce, takže výsledek nezkreslí)
emax = NaN; erms = NaN;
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
    xx = zeros(numel(idx), 1); yy = xx;
    for j = 1:numel(idx)
        [xx(j), yy(j)] = scara_fk(th1(idx(j)), th2(idx(j)), kin);
    end
    d = [x1 - x0; y1 - y0];
    u = ((xx - x0) * d(1) + (yy - y0) * d(2)) / (d' * d);
    u = min(max(u, 0), 1);
    e = hypot(xx - (x0 + u * d(1)), yy - (y0 + u * d(2)));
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