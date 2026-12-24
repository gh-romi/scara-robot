function res = prehraj_beh(run, varargin)
%PREHRAJ_BEH  Přehraje běh robota z Data Inspectoru ve 3D modelu a vyhodnotí přesnost.
%
%   prehraj_beh                 % poslední běh v Data Inspectoru
%   prehraj_beh(-2)             % předposlední běh (-1 = poslední, -2 = předposlední, ...)
%   prehraj_beh(runObj)         % Simulink.sdi.Run (např. Simulink.sdi.Run.getLatest)
%   prehraj_beh(..., 'Speed', 0.5)      % rychlost animace (1 = reálný čas), výchozí 1
%   prehraj_beh(..., 'Animate', false)  % jen grafy, bez 3D animace
%   prehraj_beh(..., 'Video', 'beh.mp4')% navíc uloží video z Mechanics Explorer
%   prehraj_beh(..., 'Model', 'scara_mb')% 3D model (výchozí scara_mb_cad = díly z CAD)
%   res = prehraj_beh(...)              % výsledky (t, poloha špičky, chyby)
%
%   Potřebné signály: theta, theta_2 (skutečné úhly motorů M1, M2). Když jsou v běhu
%   i r, r_2 (žádaný profil), počítá se chyba špičky (tip) vůči žádané dráze:
%     - během pohybu (zahrnuje zpoždění za profilem),
%     - v ustálení = na konci úseků, kde žádaná hodnota stojí (přesnost najetí na bod).
%   Pozn.: chyba je počítaná z enkodérů (přesnost řízení); vůle a průhyb ramen se
%   projeví až fyzickým měřením.
% -------------------------------------------------------------------------
if nargin < 1 || isempty(run), run = -1; end
o = struct('Speed', 1, 'Animate', true, 'Video', '', 'Model', 'scara_mb_cad');
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end

here = fileparts(fileparts(mfilename('fullpath')));   % kořen projektu (skript je v podsložce)
cd(here);
if ~evalin('base', 'exist(''scara_kin'', ''var'')'), evalin('base', 'run(''constants.m'')'); end
kin = evalin('base', 'scara_kin');

% ---- běh (run) z Data Inspectoru ----
if isnumeric(run)
    ids = Simulink.sdi.getAllRunIDs;
    assert(~isempty(ids), 'prehraj_beh: Data Inspector has no runs');
    assert(run < 0 && -run <= numel(ids), 'prehraj_beh: run index must be -1 .. -%d', numel(ids));
    run = Simulink.sdi.getRun(ids(end + 1 + run));
end
fprintf('run: %s\n', run.Name);
sig = @(nm) run.getSignalsByName(nm);
s1 = sig('theta'); s2 = sig('theta_2');
assert(~isempty(s1) && ~isempty(s2), 'prehraj_beh: run has no theta / theta_2 signals');
v1 = s1(1).Values; v2 = s2(1).Values;
t0 = v1.Time(1);
t  = v1.Time - t0;                           % společná časová osa
th = [double(v1.Data(:)), at(v2, t0, t)];
has_r = ~isempty(sig('r')) && ~isempty(sig('r_2'));
if has_r
    rr = sig('r'); rr2 = sig('r_2');
    r = [at(rr(1).Values, t0, t), at(rr2(1).Values, t0, t)];
end

% ---- kinematika: skutečná a žádaná poloha špičky ----
[xa, ya] = scara_fk(th(:, 1), th(:, 2), kin);
res = struct('t', t, 'theta', th, 'tip', [xa ya]);
fprintf('samples: %d, duration %.1f s\n', numel(t), t(end));
if has_r
    [xd, yd] = scara_fk(r(:, 1), r(:, 2), kin);
    e = hypot(xa - xd, ya - yd);             % chyba špičky (tip error) [m]
    % ustálení: konec úseků, kde žádaná hodnota (r) stojí déle než 0.3 s
    still = [false; all(abs(diff(r)) < 1e-6, 2)];
    d_on = diff([false; still; false]); i1 = find(d_on == 1); i2 = find(d_on == -1) - 1;
    keep = t(i2) - t(i1) > 0.3;
    e_end = e(i2(keep));                     % chyba na konci každého ustálení
    res.tip_ref = [xd yd]; res.err = e; res.err_hold = e_end; res.ref = r;
    fprintf('tip error during motion: RMS %.2f mm, max %.2f mm\n', 1e3 * rms(e), 1e3 * max(e));
    if ~isempty(e_end)
        fprintf('tip error at the end of %d holds: mean %.2f mm, max %.2f mm\n', ...
            numel(e_end), 1e3 * mean(e_end), 1e3 * max(e_end));
    end
end

% ---- grafy ----
f = figure('Name', ['prehraj_beh: ' run.Name], 'Position', [80 80 1200 650]);
subplot(2, 2, [1 3]); hold on; axis equal; grid on;
th_c = linspace(0, 2 * pi, 200); R = kin.L1 + kin.L2;
plot(1e3 * R * cos(th_c), 1e3 * R * sin(th_c), ':', 'Color', [0.6 0.6 0.6]);
if has_r, plot(1e3 * xd, 1e3 * yd, 'b-', 'LineWidth', 1); end
plot(1e3 * xa, 1e3 * ya, 'r-');
plot(0, 0, 'k+', 'MarkerSize', 12);
xlabel('x [mm]'); ylabel('y [mm]'); title('dráha špičky (tip path)');
if has_r, legend('dosah', 'žádaná (r)', 'skutečná (theta)', 'Location', 'best');
else, legend('dosah', 'skutečná (theta)', 'Location', 'best'); end
subplot(2, 2, 2);
plot(t, th); grid on; ylabel('úhel motoru [°]'); legend('theta (M1)', 'theta\_2 (M2)');
if has_r, hold on; set(gca, 'ColorOrderIndex', 1); plot(t, r, '--'); end
subplot(2, 2, 4);
if has_r
    plot(t, 1e3 * e); grid on; ylabel('chyba špičky [mm]'); xlabel('t [s]');
else
    text(0.1, 0.5, 'běh nemá signály r, r\_2 -> chyba se nepočítá'); axis off
end
res.figure = f;

% ---- 3D animace v Mechanics Explorer ----
if o.Animate
    m = o.Model;
    if ~bdIsLoaded(m), load_system(m); end
    assert(~strcmp(get_param(m, 'SimulationStatus'), 'running'), ...
        'prehraj_beh: %s is running (live mirror?) -- stop it first: zrcadlo_live(''stop'')', m);
    assignin('base', 'mb_in', [t th]);
    assignin('base', 'MB_LIVE', 0);            % zdroj úhlů = záznam (ne živá data)
    assignin('base', 'mb_tc', 0.005);
    set_param(m, 'SimMechanicsOpenEditorOnUpdate', 'on', 'StopTime', 'mb_in(end,1)', ...
        'EnablePacing', 'on', 'PacingRate', num2str(o.Speed));
    fprintf('3D replay in Mechanics Explorer (%.2gx real time) ...\n', o.Speed);
    sim(m);
    set_param(m, 'EnablePacing', 'off');
    set_param(m, 'Dirty', 'off');
    if ~isempty(o.Video)
        smwritevideo(m, o.Video, 'PlaybackSpeedRatio', o.Speed);
        fprintf('video saved: %s\n', o.Video);
    end
end
end

function v = at(ts, t0, t)
% hodnoty časové řady ts v časech t (posun o t0), drží poslední hodnotu (previous)
tt = ts.Time - t0; d = double(ts.Data(:));
n = min(numel(tt), numel(d));
v = interp1(tt(1:n), d(1:n), t, 'previous', 'extrap');
end
