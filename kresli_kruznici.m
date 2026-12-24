function [ok, info] = kresli_kruznici(c, r, varargin)
%KRESLI_KRUZNICI  Nakreslí kružnici fixou: střed c = [x y] [m], poloměr r [m].
%
%   kresli_kruznici([0.20 0], 0.03)                % kružnice o poloměru 30 mm kolem (200, 0) mm
%   kresli_kruznici(c, r, 'Speed', 0.015)          % rychlost kreslení [m/s] (výchozí 0.02)
%   kresli_kruznici(c, r, 'Start', 90)             % úhel bodu začátku na kružnici [deg]
%                                                  % (0 = vpravo od středu, ve směru +x)
%   kresli_kruznici(c, r, 'Dir', -1)               % po směru hodinových ručiček (výchozí +1 = proti)
%   kresli_kruznici(c, r, 'Overlap', 0.003)        % přetažení přes začátek [m], ať se kružnice uzavře
%   kresli_kruznici(c, r, 'Plot', true)            % po nakreslení graf: zadaná vs. naměřená dráha
%   kresli_kruznici(c, r, 'DryRun', true)          % jen kontrola plánu, nic se nehýbe
%   [ok, info] = kresli_kruznici(...)              % info z jed_po_draze + chyba poloměru
%
%   Postup:
%     1) celá kružnice se nejdřív zkontroluje nanečisto (jed_po_draze ... 'DryRun') ->
%        když není proveditelná (dosah, limity, singularita), fixa se ani nespustí,
%     2) pero('nahoru'), jed_na_bod na bod začátku (čeká na dojetí),
%     3) pero('dolu'), jízda po kružnici (jed_po_draze),
%     4) pero('nahoru') -- vždy, i při chybě nebo Ctrl+C.
%   Předpoklady: model (scara_hw_2m) v External mode (Connect + Run), REF_SRC = 0,
%   MODE = MODE_2 = 4, enable = enable_2 = 1; polohy serva v constants.m.
%
%   Pozn.: kružnice je lomená čára po 'Step' (výchozí 1 mm). Mezi updaty jede špička
%   rovně k dalšímu REF -> při malém poloměru a pomalém updatu se kružnice zkreslí na
%   mnohoúhelník (úsečka g mm má od oblouku odchylku g^2/(8 r)).
% -------------------------------------------------------------------------
nastav_cesty;                                  % podsložky projektu do cesty, aktuální složka = kořen
o = struct('Speed', 0.02, 'Start', 0, 'Dir', 1, 'Overlap', 0.003, 'Step', 0.001, ...
    'PenDelay', 0.4, 'Plot', false, 'DryRun', false, 'Model', 'scara_hw_2m', 'Timeout', 10);
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
m = o.Model;
ok = false; info = struct();
assert(numel(c) == 2 && isscalar(r) && r > 0, 'kresli_kruznici: use kresli_kruznici([x y], r)');
if ~evalin('base', 'exist(''scara_kin'', ''var'')'), evalin('base', 'run(''constants.m'')'); end

% body kružnice: od úhlu Start, celá otáčka + přetažení (overlap)
phi0 = deg2rad(o.Start);
dphi = 2 * pi + o.Overlap / r;
n = max(24, ceil(dphi * r / o.Step));
phi = phi0 + sign(o.Dir) * linspace(0, dphi, n + 1);
P = [c(1) + r * cos(phi); c(2) + r * sin(phi)];
p0 = P(:, 1)';
fprintf('== circle centre (%.1f, %.1f) mm, r = %.1f mm, start (%.1f, %.1f) mm, %s\n', ...
    1e3 * c(1), 1e3 * c(2), 1e3 * r, 1e3 * p0, string(ifelse(o.Dir > 0, 'CCW', 'CW')));

% 1) kontrola nanečisto -- úhly kloubů na začátku jako po jed_na_bod
popt = {'Speed', o.Speed, 'Step', o.Step, 'Model', m, 'Label', 'circle', 'Timeout', o.Timeout};
[okp, plan] = jed_po_draze(P, 'DryRun', true, popt{:});
if ~okp
    fprintf(2, 'kresli_kruznici: the circle cannot be drawn (see above), pen stays up\n');
    return
end
if o.DryRun
    ok = true; info = plan;
    if o.Plot, plot_circle(c, r, P, []); end
    return
end

% od teď vždy skončit s fixou nahoře
pen_up = onCleanup(@() pero('nahoru', 'Model', m));

% 2) přejezd na začátek s fixou nahoře
pero('nahoru', 'Model', m); pause(o.PenDelay);
[~, okb] = jed_na_bod(p0(1), p0(2), 'Wait', true, 'Model', m, 'Timeout', o.Timeout);
if ~okb, return; end

% 3) fixa dolů, kružnice
pero('dolu', 'Model', m); pause(o.PenDelay);
[ok, info] = jed_po_draze(P, popt{:});

% 4) fixa nahoru (onCleanup); vyhodnocení poloměru
if ok && isfield(info, 'meas') && ~isempty(info.meas)
    rr = hypot(info.meas(:, 1) - c(1), info.meas(:, 2) - c(2));
    on = rr > 0.5 * r;                             % jen body na kružnici (ne přejezd)
    info.rMean = mean(rr(on));
    info.rErrMax = max(abs(rr(on) - r));
    fprintf('   radius: mean %.2f mm (set %.2f mm), max radial error %.2f mm\n', ...
        1e3 * info.rMean, 1e3 * r, 1e3 * info.rErrMax);
    if o.Plot, plot_circle(c, r, P, info.meas); end
end
pause(o.PenDelay);
end

function plot_circle(c, r, P, meas)
% graf: zadaná kružnice a naměřená dráha špičky [mm]
figure('Name', 'kresli_kruznici');
plot(1e3 * P(1, :), 1e3 * P(2, :), 'k--', 1e3 * P(1, 1), 1e3 * P(2, 1), 'ko'); hold on
if ~isempty(meas), plot(1e3 * meas(:, 1), 1e3 * meas(:, 2), 'r'); end
plot(1e3 * c(1), 1e3 * c(2), 'k+');
axis equal; grid on; xlabel('x [mm]'); ylabel('y [mm]');
title(sprintf('circle r = %.1f mm', 1e3 * r));
if ~isempty(meas), legend('set', 'start', 'measured'); else, legend('set', 'start'); end
end

function v = ifelse(cnd, a, b)
% podmíněný výraz (if-else) v jednom řádku
if cnd, v = a; else, v = b; end
end
