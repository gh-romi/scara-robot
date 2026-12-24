function [ok, info] = kresli_primku(p0, p1, varargin)
%KRESLI_PRIMKU  Nakreslí jednu úsečku fixou: přejezd na začátek (fixa nahoře),
%  spuštění fixy, rovná čára do konce, zvednutí fixy.
%
%   kresli_primku([0.20 -0.05], [0.20 0.05])           % body [x y] v metrech
%   kresli_primku(p0, p1, 'Speed', 0.02)               % rychlost kreslení [m/s] (výchozí 0.03)
%   kresli_primku(p0, p1, 'PenDelay', 0.5)             % čekání na servo [s] (výchozí 0.4)
%   kresli_primku(p0, p1, 'DryRun', true)              % jen kontrola plánu, nic se nehýbe
%   [ok, info] = kresli_primku(...)                    % info z jed_primo (čas, chyba od přímky)
%
%   Postup:
%     1) celá dráha se nejdřív zkontroluje nanečisto (jed_primo ... 'DryRun') ->
%        když není proveditelná (dosah, limity, singularita), fixa se ani nespustí,
%     2) pero('nahoru'), jed_na_bod na začátek (čeká na dojetí),
%     3) pero('dolu'), jed_primo do konce úsečky,
%     4) pero('nahoru') -- vždy, i při chybě nebo Ctrl+C.
%   Předpoklady: model (scara_hw_2m) v External mode (Connect + Run), REF_SRC = 0,
%   MODE = MODE_2 = 4, enable = enable_2 = 1; polohy serva servo_up_us / servo_down_us
%   v constants.m (najdi je funkcí servo_test).
% -------------------------------------------------------------------------
nastav_cesty;                                  % podsložky projektu do cesty, aktuální složka = kořen
o = struct('Speed', 0.03, 'PenDelay', 0.4, 'DryRun', false, 'Model', 'scara_hw_2m', 'Timeout', 10);
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
m = o.Model;
ok = false; info = struct();
if ~evalin('base', 'exist(''scara_kin'', ''var'')'), evalin('base', 'run(''constants.m'')'); end
fprintf('== line (%.1f, %.1f) -> (%.1f, %.1f) mm, length %.1f mm\n', 1e3 * p0, 1e3 * p1, ...
    1e3 * hypot(p1(1) - p0(1), p1(2) - p0(2)));

% 1) kontrola nanečisto (stejný výpočet jako skutečný pohyb, od začátku úsečky)
[okp, plan] = jed_primo(p1(1), p1(2), 'From', p0, 'DryRun', true, 'Speed', o.Speed, 'Model', m);
if ~okp
    fprintf(2, 'kresli_primku: the line cannot be drawn (see above), pen stays up\n');
    return
end
if o.DryRun
    ok = true; info = plan;
    return
end

% od teď vždy skončit s fixou nahoře
pen_up = onCleanup(@() pero('nahoru', 'Model', m));

% 2) přejezd na začátek s fixou nahoře
pero('nahoru', 'Model', m); pause(o.PenDelay);
[~, okb] = jed_na_bod(p0(1), p0(2), 'Wait', true, 'Model', m, 'Timeout', o.Timeout);
if ~okb, return; end

% 3) fixa dolů, úsečka
pero('dolu', 'Model', m); pause(o.PenDelay);
[ok, info] = jed_primo(p1(1), p1(2), 'Speed', o.Speed, 'Model', m, 'Timeout', o.Timeout);

% 4) fixa nahoru (onCleanup), krátké čekání, ať se zvedne dřív, než přijde další povel
pause(o.PenDelay);
end
