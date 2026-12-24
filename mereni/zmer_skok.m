function vys = zmer_skok(kloub, skok, varargin)
%ZMER_SKOK  Změří odezvu kloubu na skok žádané hodnoty na robotu (kaskáda, MODE 4)
%  a uloží graf se stejnými osami jako simulace (dokumentace/obrazky/generuj_obrazky.m).
%
%   zmer_skok(1, 45)          % kloub 1: skok z aktuální žádané hodnoty o +45°
%   zmer_skok(2, 45)          % kloub 2
%   zmer_skok(1, 45, 'Hold', 3)   % doba záznamu po skoku [s] (výchozí 2.5)
%
%  Předpoklady: scara_hw_2m v External mode (Connect + Run), enable = enable_2 = 1,
%  MODE = MODE_2 = 4, REF_SRC = REF_SRC_2 = 0, kloub má na obě strany volno > skok.
%  Výsledek: dokumentace/obrazky/odezva_mereni_kloub<N>.png (+ .mat), vypíše překmit
%  a dobu ustálení do ±2 % skoku (stejně jako u simulace).
%  !! Zatím neověřeno na hardwaru (napsáno 9. 12. 2026 bez připojeného robota).
% -------------------------------------------------------------------------
o = struct('Hold', 2.5, 'Model', 'scara_hw_2m');
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
m = o.Model;
assert(ismember(kloub, [1 2]), 'zmer_skok: kloub must be 1 or 2');
sfx = {'', '_2'};
st = '';
if bdIsLoaded(m), st = get_param(m, 'SimulationStatus'); end
assert(any(strcmp(st, {'external', 'running'})), 'zmer_skok: %s is not running (Connect + Run first)', m);

refn = ['REF' sfx{kloub}];
r0 = evalin('base', refn);
r1 = r0 + skok;
lim = evalin('base', ['[theta_min' sfx{kloub} ' theta_max' sfx{kloub} ']']);
assert(r1 > lim(1) && r1 < lim(2), 'zmer_skok: target %.1f deg is outside the limits', r1);

% čas skoku v záznamu = čas, kdy se REF na desce opravdu změní -> najde se ze signálu r
pause(1.0);
assignin('base', refn, r1);
set_param(m, 'SimulationCommand', 'update');
pause(o.Hold + 1.0);

r = posledni_beh(m);
assert(~isempty(r), 'zmer_skok: no run of %s in the Data Inspector', m);
th = r.getSignalsByName(['theta' sfx{kloub}]);
rr = r.getSignalsByName(['r' sfx{kloub}]);
uu = r.getSignalsByName(['u' sfx{kloub}]);
assert(~isempty(th) && ~isempty(rr), 'zmer_skok: signals theta/r not streamed');
t = th(1).Values.Time; y = double(th(1).Values.Data(:));
rv = interp1(rr(1).Values.Time, double(rr(1).Values.Data(:)), t, 'previous', 'extrap');
% začátek profilu = vzorek po posledním výskytu r = r0 (dřívější pohyby v témže
% záznamu se tím přeskočí)
kz = find(abs(rv - r0) < 1e-3, 1, 'last');
assert(~isempty(kz) && kz < numel(rv) && abs(rv(end) - r1) < 0.5, ...
    'zmer_skok: the step was not found in the record');
k0 = kz + 1;
t_skok = t(k0);
sel = t >= t_skok - 0.2 & t <= t_skok + o.Hold;
t = t(sel) - (t_skok - 0.2); y = y(sel) - r0; rv = rv(sel) - r0;
u = zeros(size(t));
if ~isempty(uu)
    u = interp1(uu(1).Values.Time - (t_skok - 0.2), double(uu(1).Values.Data(:)), t, 'previous', 'extrap');
end
os = max(0, (max(y) - skok) / skok * 100);
mimo = find(abs(y - skok) > 0.02 * abs(skok), 1, 'last');
if isempty(mimo), ts = 0; else, ts = t(min(mimo + 1, numel(t))) - 0.2; end
fprintf('joint %d: overshoot %.2f %%, settling (2 %%) %.2f s, end error %.2f deg\n', ...
    kloub, os, ts, y(end) - skok);
vys = struct('t', t, 'theta', y, 'r', rv, 'u', u, 'os', os, 'ts', ts);

f = figure('Color', 'w', 'Position', [100 100 450 520]);
subplot(2, 1, 1);
plot(t, rv, 'k--', t, y, 'b', 'LineWidth', 1.2); grid on
xlabel('čas t (s)'); ylabel('úhel \theta (°)');
title(sprintf('kloub %d (M%d), měření: skok %g°, překmit %.1f %%, t_{ust} %.2f s', ...
    kloub, kloub, skok, os, ts));
legend('profil žádané hodnoty r', 'poloha \theta', 'Location', 'southeast');
subplot(2, 1, 2);
plot(t, u, 'r'); grid on; ylim([-0.7 0.7]);
xlabel('čas t (s)'); ylabel('střída u (–)'); title('akční veličina');
here = fileparts(fileparts(mfilename('fullpath')));   % kořen projektu (skript je v podsložce)
exportgraphics(f, fullfile(here, 'dokumentace', 'obrazky', sprintf('odezva_mereni_kloub%d.png', kloub)), ...
    'Resolution', 150);
save(fullfile(here, 'dokumentace', 'obrazky', sprintf('odezva_mereni_kloub%d.mat', kloub)), 'vys', 'skok');
end
