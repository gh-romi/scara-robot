function [th1, th2, ok, msg] = scara_ik(x, y, kin, th_now)
%SCARA_IK  Inverzní kinematika (inverse kinematics) 2kloubové SCARA v rovině.
%
%   [theta, theta_2, ok, msg] = scara_ik(x, y, scara_kin, [theta_now theta_2_now])
%
%   x, y    ... požadovaná poloha špičky [m]
%   kin     ... struktura scara_kin z constants.m (L1, L2, dir, off, lim1)
%   th_now  ... aktuální úhly motorů [°] (výchozí [0 0]); podle nich se volí
%               konfigurace lokte (elbow) a otáčka motoru M2
%   th1,th2 ... úhly motorů M1, M2 [°] (hodnoty pro REF, REF_2)
%   ok      ... false, když bod není dosažitelný (mimo dosah nebo mimo limit kloubu 1)
%   msg     ... popis důvodu
%
%   Ze dvou řešení (loket vlevo / vpravo) se vybere to, které je v limitu kloubu 1
%   (kin.lim1) a nejblíž aktuálním úhlům. Pro M2 se theta_2 volí z
%   otáček +-360° tak, aby byla v limitu kin.lim2 (kabely serva) a nejblíž aktuální hodnotě.

if nargin < 4 || isempty(th_now), th_now = [0 0]; end
L1 = kin.L1; L2 = kin.L2;
th1 = NaN; th2 = NaN; ok = false;
r = hypot(x, y);

if r > L1 + L2 + 1e-12 || r < abs(L1 - L2) - 1e-12
    msg = sprintf('point (%.1f, %.1f) mm out of reach (r = %.1f mm, reach %.1f..%.1f mm)', ...
        1e3 * x, 1e3 * y, 1e3 * r, 1e3 * abs(L1 - L2), 1e3 * (L1 + L2));
    return
end

c2 = (r^2 - L1^2 - L2^2) / (2 * L1 * L2);    % cos(q2)
c2 = max(-1, min(1, c2));
cand = [];                                   % kandidáti [th1 th2 cena]
for sgn = [1 -1]                             % dvě konfigurace lokte (elbow)
    q2 = sgn * acosd(c2);
    if r < 1e-9
        q1 = kin.dir(1) * th_now(1) + kin.off(1);   % singularita ve středu: q1 libovolné
    else
        q1 = atan2d(y, x) - atan2d(L2 * sind(q2), L1 + L2 * cosd(q2));
    end
    t1 = (q1 - kin.off(1)) / kin.dir(1);
    t1 = t1 - 360 * round((t1 - th_now(1)) / 360);  % nejbližší otáčka k aktuálnímu úhlu
    if t1 < kin.lim1(1) || t1 > kin.lim1(2)         % zkusit i sousední otáčky
        alt = t1 + [-360 360];
        alt = alt(alt >= kin.lim1(1) & alt <= kin.lim1(2));
        if isempty(alt), continue; end
        [~, k] = min(abs(alt - th_now(1))); t1 = alt(k);
    end
    t2 = (q2 - kin.off(2)) / kin.dir(2);
    t2 = t2 - 360 * round((t2 - th_now(2)) / 360);  % nejkratší cesta k aktuálnímu úhlu
    if isfield(kin, 'lim2')                          % limit M2 (kabely serva): jen otáčky v limitu
        alt = t2 + 360 * (-2:2);
        alt = alt(alt >= kin.lim2(1) & alt <= kin.lim2(2));
        if isempty(alt), continue; end
        [~, k] = min(abs(alt - th_now(2))); t2 = alt(k);
    end
    cand(end+1, :) = [t1, t2, abs(t1 - th_now(1)) + abs(t2 - th_now(2))]; %#ok<AGROW>
end

if isempty(cand)
    msg = sprintf('point (%.1f, %.1f) mm needs a joint outside its limits (J1 [%g, %g] deg)', ...
        1e3 * x, 1e3 * y, kin.lim1(1), kin.lim1(2));
    return
end
[~, k] = min(cand(:, 3));
th1 = cand(k, 1); th2 = cand(k, 2); ok = true; msg = '';
end
