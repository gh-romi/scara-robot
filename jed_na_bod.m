function [th, ok] = jed_na_bod(x, y, varargin)
%JED_NA_BOD  Pošle robota (scara_hw_2m na desce) na bod [x, y] v ploše.
%
%   jed_na_bod(0.20, 0.05)              % bod v metrech (x, y) v souřadnicích základny
%   jed_na_bod(0.20, 0.05, 'Wait', true)% počká na dojetí a vypíše chybu špičky
%   jed_na_bod(..., 'Model', 'scara_hw_2m_test')  % jiný model (výchozí scara_hw_2m)
%   [th, ok] = jed_na_bod(...)          % th = [REF REF_2] (úhly motorů [°])
%
%   Postup: inverzní kinematika (scara_ik) -> REF, REF_2 do pracovního prostoru ->
%   update na desku (External mode). Předpoklady:
%     - model (scara_hw_2m) běží v External mode (Connect + Run),
%     - REF_SRC = 0 a REF_SRC_2 = 0 (žádaná hodnota z konstant REF / REF_2),
%     - MODE = MODE_2 = 4 (kaskáda) nebo jiný polohový režim, enable = enable_2 = 1.
%   Konfigurace lokte se volí podle aktuálních úhlů (poslední hodnoty theta, theta_2
%   z běžícího záznamu Data Inspectoru, jinak poslední REF, REF_2).
% -------------------------------------------------------------------------
nastav_cesty;                                  % podsložky projektu do cesty, aktuální složka = kořen
o = struct('Wait', false, 'Timeout', 10, 'Tol', 0.5, 'Model', 'scara_hw_2m');
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
m = o.Model;
kin = evalin('base', 'scara_kin');

st = '';
if bdIsLoaded(m), st = get_param(m, 'SimulationStatus'); end
assert(strcmp(st, 'external') || strcmp(st, 'running'), ...
    'jed_na_bod: %s is not running in External mode (Connect + Run first)', m);
src = [base_or('REF_SRC', 0) base_or('REF_SRC_2', 0)];
if any(src ~= 0)
    warning('jed_na_bod:refsrc', 'REF_SRC = %g, REF_SRC_2 = %g -> board follows the test signal, not REF', src);
end

th_now = measured_angles(m);
if any(isnan(th_now)), th_now = [base_or('REF', 0) base_or('REF_2', 0)]; end
[t1, t2, ok, msg] = scara_ik(x, y, kin, th_now);
th = [t1 t2];
if ~ok
    fprintf(2, 'jed_na_bod: %s\n', msg);
    return
end
assignin('base', 'REF', t1);
assignin('base', 'REF_2', t2);
tu = tic;
set_param(m, 'SimulationCommand', 'update');
fprintf('-> (%.1f, %.1f) mm: REF = %.2f deg, REF_2 = %.2f deg (update %.2f s)\n', ...
    1e3 * x, 1e3 * y, t1, t2, toc(tu));

if o.Wait
    t0 = tic;
    while toc(t0) < o.Timeout
        pause(0.2);
        a = measured_angles(m);
        if all(abs(a - th) < o.Tol), break; end
    end
    a = measured_angles(m);
    [xa, ya] = scara_fk(a(1), a(2), kin);
    fprintf('   arrived after %.1f s: theta = [%.2f %.2f] deg, tip error %.2f mm\n', ...
        toc(t0), a, 1e3 * hypot(xa - x, ya - y));
end
end

function a = measured_angles(m)
% poslední naměřené úhly z běžícího běhu v Data Inspectoru (NaN, když nejsou)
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
