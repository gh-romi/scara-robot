%% generuj_obrazky.m – obrázky pro závěrečnou zprávu (dokumentace/zaverecna_prace.md)
%
%  1) odezva_simulace.png   – simulace skoku žádané hodnoty o 45° pro kloub 1 (M1)
%                             a kloub 2 (M2): model scara_sw_test.slx (mrtvé pásmo,
%                             1. řád K, tau, kvantizace enkodéru, stejná kaskáda jako
%                             firmware), parametry z constants.m
%  2) identifikace_motoru.png – naměřené rychlosti z identifikace (zmer_motory.m)
%                             proti modelu 1. řádu (data zmer_motory_debug.mat / .mat)
%
%  Spuštění: z kořene projektu  run('dokumentace/obrazky/generuj_obrazky.m')
% -------------------------------------------------------------------------
koren = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cd(koren);
nastav_cesty;                                  % simulace/scara_sw_test.slx do cesty
vystup = fullfile(koren, 'dokumentace', 'obrazky');
evalin('base', 'run(''constants.m'')');

%% 1) simulace skoku 45°
skok = 45;                       % [°] skok žádané hodnoty
T_end = 2.5;                     % [s] délka simulace
model = 'scara_sw_test';
load_system(model);
klouby = {'kloub 1 (M1)', 'kloub 2 (M2)'};
sfx = {'', '_2'};
vys = struct('t', {}, 'theta', {}, 'r', {}, 'u', {}, 'os', {}, 'ts', {});
for j = 1:2
    in = Simulink.SimulationInput(model);
    in = in.setModelParameter('StopTime', num2str(T_end));
    % parametry daného motoru do jmen, která používá model (bez přípony)
    for nv = {'K', 'tau', 'u0', 'KV', 'KIV', 'VMAX', 'AMAX', 'CPR', 'KPOS'}
        src = nv{1};
        if j == 2
            switch nv{1}
                case 'K',   src = 'K_2';
                case 'tau', src = 'tau_2';
                case 'u0',  src = 'u0_2';
                otherwise,  src = [nv{1} '_2'];
            end
        end
        in = in.setVariable(nv{1}, evalin('base', src));
    end
    % žádaná hodnota jde v scara_sw_test z bloku Repeating Sequence -> jen pro tuto
    % simulaci (model se neukládá) nahradit skokem 0 -> skok v čase 0,2 s
    rs = [model '/Repeating Sequence'];
    in = in.setBlockParameter(rs, 'rep_seq_t', sprintf('[0 0.2 0.2001 %g]', 10 * T_end));
    in = in.setBlockParameter(rs, 'rep_seq_y', sprintf('[0 0 %g %g]', skok, skok));
    in = in.setVariable('MODE', 4);
    in = in.setVariable('PROFILE', 1);
    in = in.setVariable('enable', 1);
    in = in.setVariable('DIST', 0);
    out = sim(in);
    ls = out.logsout;
    th = ls.getElement('theta_deg').Values;
    r  = ls.getElement('r_deg').Values;
    u  = ls.getElement('u_sat').Values;
    t = th.Time; y = double(th.Data(:));
    rr = interp1(r.Time, double(r.Data(:)), t, 'previous', 'extrap');
    uu = interp1(u.Time, double(u.Data(:)), t, 'previous', 'extrap');
    % překmit vůči žádané hodnotě a doba ustálení do pásma ±2 % skoku
    os = max(0, (max(y) - skok) / skok * 100);
    tol = 0.02 * skok;
    mimo = find(abs(y - skok) > tol, 1, 'last');
    t_skok = 0.2;                    % [s] čas skoku (viz rep_seq_t)
    if isempty(mimo), ts = 0; else, ts = t(min(mimo + 1, numel(t))) - t_skok; end
    vys(j) = struct('t', t, 'theta', y, 'r', rr, 'u', uu, 'os', os, 'ts', ts);
    fprintf('%s: overshoot %.2f %%, settling (2 %%) %.2f s, theta(end) %.2f deg\n', ...
        klouby{j}, os, ts, y(end));
end

f = figure('Color', 'w', 'Position', [100 100 900 520]);
for j = 1:2
    subplot(2, 2, j);
    plot(vys(j).t, vys(j).r, 'k--', vys(j).t, vys(j).theta, 'b', 'LineWidth', 1.2); grid on
    xlabel('čas t (s)'); ylabel('úhel \theta (°)');
    title(sprintf('%s: skok %d°, překmit %.1f %%, t_{ust} %.2f s', klouby{j}, skok, vys(j).os, vys(j).ts));
    legend('profil žádané hodnoty r', 'poloha \theta', 'Location', 'southeast');
    ylim([0 skok * 1.15]);
    subplot(2, 2, 2 + j);
    plot(vys(j).t, vys(j).u, 'r', 'LineWidth', 1.0); grid on
    xlabel('čas t (s)'); ylabel('střída u (–)');
    title(sprintf('%s: akční veličina', klouby{j}));
    ylim([-0.7 0.7]);
end
exportgraphics(f, fullfile(vystup, 'odezva_simulace.png'), 'Resolution', 150);
close(f);
save(fullfile(vystup, 'odezva_simulace.mat'), 'vys', 'skok');

%% 2) identifikace motorů (běh B zmer_motory: skoky střídy v otevřené smyčce)
f = figure('Color', 'w', 'Position', [100 100 900 360]);
zdroje = {'zmer_motory_debug.mat'};
D = load(fullfile(koren, 'mereni', zdroje{1}));
mots = D.mots;
par = {[evalin('base', 'M1_K') evalin('base', 'M1_tau') evalin('base', 'M1_u0')], ...
       [evalin('base', 'M2_K') evalin('base', 'M2_tau') evalin('base', 'M2_u0')]};
for i = mots
    d = D.dB{i};
    subplot(1, numel(mots), find(mots == i));
    % model 1. řádu s mrtvým pásmem (Euler, krok záznamu)
    p = par{i}; w = zeros(size(d.t));
    for k = 2:numel(d.t)
        dt = d.t(k) - d.t(k-1);
        ue = sign(d.u(k-1)) * max(abs(d.u(k-1)) - p(3), 0);
        w(k) = w(k-1) + dt / p(2) * (p(1) * ue - w(k-1));
    end
    plot(d.t, d.omega, 'Color', [0.6 0.6 0.6]); hold on
    plot(d.t, w, 'b', 'LineWidth', 1.2); grid on
    xlabel('čas t (s)'); ylabel('rychlost \omega (°/s)');
    title(sprintf('M%d: K = %g °/s, \\tau = %.0f ms, u_0 = %.2f', i, p(1), 1e3 * p(2), p(3)));
    legend('změřeno (enkodér)', 'model 1. řádu', 'Location', 'best');
end
exportgraphics(f, fullfile(vystup, 'identifikace_motoru.png'), 'Resolution', 150);
close(f);
fprintf('obrazky ulozeny do %s\n', vystup);
