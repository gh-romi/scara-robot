function zmer_motory(mots, varargin)
%ZMER_MOTORY  Automaticky změří K, tau a u0 motorů M1 a M2 NAJEDNOU (scara_hw_2m na desce).
%
%   zmer_motory           % oba motory současně (12 V ZAPNUTO, ramena volná, ruce PRYČ)
%   zmer_motory(1)        % jen M1
%   zmer_motory(2)        % jen M2
%   zmer_motory(1, 'Hold', false)  % druhý motor NEdržet v poloze (výchozí: držet, když se
%                                  % měří jen jeden motor -- reakce ramen ho jinak rozhoupe)
%   zmer_motory(..., 'Probe', 0.3) % střída sondy v běhu A (výchozí 0.25)
%
%  S namontovanými rameny (8. 12. 2026) doporučené pořadí: nejdřív zmer_motory(2),
%  výsledky M2_* zapsat do constants.m (regulátor M2 se přepočítá), pak
%  zmer_motory(1) s ramenem 2 nataženým (theta_2 = 0) -- M2 se během měření M1
%  drží v poloze, takže setrvačnost kloubu 1 odpovídá natažené (nejhorší) póze.
%
%  Vychází z cvika/CV4/rychla_cesta/zmer_motor.m (verze pro SCARA). Rozdíly:
%   - model scara_hw_2m.slx (M1 + M2), parametry z constants.m (ne parametry.m),
%   - všechny povely jdou na vybrané motory SOUČASNĚ (jedna relace External
%     mode na běh), každý motor má vlastní směr (s) a vlastní vyhodnocení,
%   - proměnné a signály M2 mají příponu (suffix) _2 (u_manual_2, theta_2, ...).
%
%  CO DĚLÁ (tři krátké běhy na desce, celkem ~35 s):
%    A  sonda (probe):  u = +Probe 0.5 s v OTEVŘENÉ smyčce; když theta vzrostlo,
%                   návrat uzavřenou smyčkou, jinak opačným pulsem -Probe ->
%                   hýbe se motor, kterým směrem, hrubé K = omega/u.
%                   Když u > 0 theta snižuje (prohozená polarita), skript tady
%                   SKONČÍ -- uzavřená smyčka by rameno roztočila.
%    C  mrtvé pásmo (dead band): u se mění 0.05..0.35 nahoru a dolů po malých
%                   krocích -> u0+ a u0- (střída, při které se rameno rozjede)
%    B  skoky (steps): pohon dojede na přibližně -(R-10) ° (rezerva), zastaví,
%                   pak dva skoky v otevřené smyčce u = UA a u = UB = UA + 0.2
%                   (UA = u0 + 0.12, aspoň 0.2) -> rychlosti na ustálených úsecích
%                   dají K = (omega2 - omega1)/(UB - UA)
%                   a doba náběhu na 63 % dá tau
%  Pohyb zůstává uvnitř softwarových limitů z constants.m (R = min(|limity|) - 15 °).
%  Doby kroků jsou pro oba motory stejné (bere se kratší z obou plánů), takže
%  rozsah hlídá motor s užšími limity (M1 = kloub 1 ±120°, M2 = kloub 2 ±180°).
%  Každý běh končí NÁVRATEM DO 0
%  V UZAVŘENÉ SMYČCE (kaskáda, MODE 4, profil) po pauze 1.5 s; záznam se v této
%  pauze ořízne, takže návrat se nevyhodnocuje.
%  => ZAČÍNEJ S OBĚMA RAMENY UPROSTŘED (0 °) jejich rozsahu.
%  Každý běh začíná softwarovým nulováním (HOME) a pohon se na konci vypne
%  v každém případě.
%
%  VÝSLEDEK: vypíše řádky M1_K = ...; M2_K = ...; atd. k vložení do constants.m
%  (sekce 1b / 1c) a uloží zmer_motory.mat + zmer_motory.png do složky mereni/.
%  CPR se NEMĚŘÍ (20 otáček rukou), bere se z constants.m -- a K se s CPR škáluje.
% -------------------------------------------------------------------------
if nargin < 1 || isempty(mots), mots = [1 2]; end
mots = unique(mots(:)');
assert(all(ismember(mots, [1 2])), 'zmer_motory: motors must be 1, 2 or [1 2]');
opt = struct('Hold', isscalar(mots), 'Probe', 0.25);
for k = 1:2:numel(varargin), opt.(varargin{k}) = varargin{k + 1}; end
u_probe = opt.Probe;                         % střída sondy (probe) v běhu A
other = setdiff(1:2, mots);                  % nevybraný motor
hold_other = opt.Hold && ~isempty(other);    % držet nevybraný motor v poloze (kaskáda)
here = fileparts(fileparts(mfilename('fullpath')));   % kořen projektu (skript je v podsložce)
cd(here);
mer = fullfile(here, 'mereni');                  % výstupy měření (verzované v gitu)
if ~isfolder(mer), mkdir(mer); end
model = 'scara_hw_2m';
sfx = {'', '_2'};                            % přípona (suffix) proměnných/signálů M1, M2
mname = {'M1', 'M2'};                        % jméno (name) motoru

% --- příprava modelu: parametry, build ------------------------------------
evalin('base', 'run(''constants.m'')');     % hodnoty v pracovním prostoru (CPR, u_max, ...)
CPRw = zeros(1, 2); R = inf(1, 2);           % CPR a použitelný poloviční rozsah (range) pro každý motor
for i = mots
    CPRw(i) = evalin('base', ['CPR' sfx{i}]);
    R(i) = min(evalin('base', ['theta_max' sfx{i}]), -evalin('base', ['theta_min' sfx{i}])) - 15;
    assert(R(i) >= 60, 'zmer_motory: %s software limits too narrow (R = %g deg)', mname{i}, R(i));
    fprintf('%s: CPR = %d, motion kept within +-%g deg\n', mname{i}, CPRw(i), R(i));
end
if ~bdIsLoaded(model)
    load_system([model '.slx']);
else
    assert(strcmp(get_param(model, 'Dirty'), 'off'), ...
        'zmer_motory: %s has unsaved changes -- save or close it first', model);
end
% generovaný kód se ukládá do kořene projektu (scara_hw_2m_ert_rtw, v .gitignore),
% stejně jako při sestavení z GUI -- jinak build odmítne pracovat vedle této složky
Simulink.fileGenControl('reset');
set_param(model, 'SimulationMode', 'external');
fprintf('building %s (skipped when up to date) ...\n', model);
slbuild(model);

% regulátory musí pouštět u_manual přímo na výstup: MODE 0 (i nevybraný motor
% zůstává s enable = 0, tedy bez pohybu)
for i = 1:2
    for nv = {'MODE', 'PROFILE', 'REF', 'DIST', 'U0C', 'enable', 'u_manual', 'REF_SRC'}
        assignin('base', [nv{1} sfx{i}], 0);
    end
end
% nevybraný motor: držet v poloze, kde byl při HOME (kaskáda MODE 4, REF = 0)
if hold_other
    for nv = {'MODE', 4; 'PROFILE', 1; 'U0C', 1; 'enable', 1}'
        assignin('base', [nv{1} sfx{other}], nv{2});
    end
    fprintf('%s is held in position (MODE 4) during the measurement\n', mname{other});
end

% Do Data Inspectoru jen potřebné signály: model streamuje 28 signálů a sériová
% linka je pak tak vytížená, že každá změna parametru (update) trvá ~1.4 s
% (25. 11. 2026). Po měření se původní výběr obnoví (safe_off).
keep = {};
for i = mots, keep = [keep, strcat({'theta', 'omega', 'u'}, sfx{i})]; end %#ok<AGROW>
offList = stream_only(model, keep);
lat = 0;                                     % odhad zpoždění (latency) jednoho update [s]

cleanup = onCleanup(@() safe_off(model, offList));  % úklid (cleanup) i při chybě nebo Ctrl+C

% ================= BĚH A: sonda (probe) =================
% návrat jen v otevřené smyčce -> nepřesný: tolerance 0.3*R (M1: ~31 °); M2 je bez
% limitu (R obrovské), u něj se nekontroluje -- další běh si nulu nastaví přes HOME
dA = run_board(sprintf('A: probe u=+%.2f', u_probe), @probe_sched, 0.3 * R);
w015 = zeros(1, 2); s = zeros(1, 2); dth = zeros(1, 2);
for i = mots
    d = dA{i};
    blk = ublocks(d, 0.10);
    assert(~isempty(blk), '%s: no duty reached the motor -- enable/STBY problem', mname{i});
    % rychlost ze sklonu (slope) theta, ne z mediánu omega: omega je rozdíl enkodéru
    % za jeden krok, kvantovaný po ~18 °/s -- s rameny jede sonda jen ~20 °/s a medián
    % dával 0 nebo 18 (8. 12. 2026)
    iw = win(d, blk(1), 0.6);
    pw = polyfit(d.t(iw), d.theta(iw), 1);
    w015(i) = pw(1);
    dth(i) = d.theta(blk(1).i2) - d.theta(blk(1).i1);   % posun během u = +u_probe
    assert(abs(dth(i)) > 3 && abs(w015(i)) > 5, ['%s did not move at u=%.2f (delta %.1f deg, ' ...
        'omega %.0f deg/s) -- is 12 V ON? Try a larger probe: zmer_motory(%d, ''Probe'', 0.35)'], ...
        mname{i}, u_probe, dth(i), w015(i), i);
    % směr (s = sign) z rychlosti na ustáleném úseku
    s(i) = sign(w015(i));
    if s(i) == 0, s(i) = sign(dth(i)); end
    assert(s(i) ~= 0, '%s: direction of motion for u>0 could not be determined', mname{i});
    fprintf('RUN A %s: u>0 moves theta %s (delta %+.1f deg), omega %.0f deg/s -> rough K = %.0f\n', ...
        mname{i}, string(ifelse(s(i) > 0, "UP", "DOWN")), dth(i), w015(i), abs(w015(i)) / u_probe);
end
% Uzavřená smyčka (návraty do 0, regulátory v modelu) předpokládá, že u > 0
% zvyšuje theta. Při s = -1 by regulátor rameno roztočil -> dál nepokračovat.
bad = mots(s(mots) < 0);
if ~isempty(bad)
    lead = {'BO1 <-> BO2', 'AO1 <-> AO2'};   % M1 = kanál B, M2 = kanál A (od 26. 11. 2026)
    error(['zmer_motory: %s -- u>0 DECREASES theta (motor polarity reversed). Closed loop ' ...
        'would run away. Swap the motor leads (%s) and run again.'], ...
        strjoin(mname(bad), ', '), strjoin(lead(bad), ', '));
end

% ================= BĚH C: průchod mrtvým pásmem (dead-band sweep) =================
us = 0.05:0.02:0.35;                         % úrovně střídy u pro průchod (sweep)
dC = run_board('C: dead-band sweep', @sweep_sched);
u0p = zeros(1, 2); u0m = zeros(1, 2); u0 = zeros(1, 2);
for i = mots
    [u0p(i), u0m(i)] = deadband_from(dC{i}, us, s(i));
    u0(i) = (abs(u0p(i)) + abs(u0m(i))) / 2;
    fprintf('RUN C %s: u0+ = %.2f, u0- = %.2f\n', mname{i}, u0p(i), u0m(i));
    assert(u0(i) < 0.25, ['%s: dead band u0 = %.2f too large for the step plan ' ...
        '(motor stuck or not moving in one direction?)'], mname{i}, u0(i));
end

% ================= BĚH B: K a tau =================
% plán (plan) pro každý motor zvlášť, pak společné doby = kratší z obou
% úrovně skoků podle mrtvého pásma: UA = u0 + 0.12 (aspoň 0.2), UB = UA + 0.2 (max 0.55)
UA = max(0.2, round(max(u0(mots)) + 0.12, 2)); UB = min(UA + 0.2, 0.55);
ud = min(0.45, max(0.3, round(max(u0(mots)) + 0.15, 2)));   % střída přejezdu (drive)
K_est = zeros(1, 2); td = inf(1, 2); t1s = inf(1, 2); t2s_ = inf(1, 2);
for i = mots
    K_est(i) = abs(w015(i)) / max(u_probe - u0(i), 0.05);   % odhad (estimate) K opravený o mrtvé pásmo
    avail = 2 * R(i) - 20;                               % ° dostupné (available) pro oba skoky
    td(i)  = min(1.2, (R(i) - 10) / (K_est(i) * (ud - u0(i))));    % přejezd na přibližně -(R-10) °
    t1s(i) = min(0.6, 0.3 * avail / (K_est(i) * (UA - u0(i))));    % skok 1: ~30 % z avail
    t2s_(i) = min(0.6, 0.7 * avail / (K_est(i) * (UB - u0(i))));   % skok 2: ~70 % z avail
end
t_drive = min(td); t1 = min(t1s); t2 = min(t2s_);
udrive = -s * ud;                            % střída pro přejezd (drive) na začátek rozsahu
fprintf('RUN B plan: drive u=%.2f %.2f s | coast 0.8 s | steps %.2f s (u=%.2f), %.2f s (u=%.2f)\n', ...
    ud, t_drive, t1, UA, t2, UB);
for i = mots
    fprintf('  %s (K_est %.0f, s %+d): expected travel %.0f deg, then +%.0f, +%.0f deg\n', ...
        mname{i}, K_est(i), s(i), -K_est(i)*(ud-u0(i))*t_drive, ...
        K_est(i)*(UA-u0(i))*t1, K_est(i)*(UB-u0(i))*t2);
end
assert(min(t1, t2) >= 0.25, 'steps too short for a plateau (%.2f / %.2f s) -- widen limits', t1, t2);
dB = run_board('B: K and tau steps', @steps_sched);
save(fullfile(mer, 'zmer_motory_debug.mat'), 'dA', 'dC', 'dB', 'us', 'mots');   % pro pozdější rozbor (debug)

% ---- vyhodnocení každého motoru ----
res = struct('K', {}, 'tau', {}, 'u0_plus', {}, 'u0_minus', {}, 'CPR', {}, 'rms', {});
wmod = cell(1, 2);                           % omega modelu (model) pro graf
for i = mots
    d = dB{i};
    blkB = ublocks(d, 0.10);
    assert(numel(blkB) >= 2, '%s: step record incomplete -- run again', mname{i});
    steps = blkB(end);                       % poslední blok = skoky (steps)
    i2s = find(abs(d.u) >= (UA + UB) / 2 & (1:numel(d.u))' >= steps.i1, 1);   % index začátku skoku 2
    assert(~isempty(i2s), '%s: step2 level not found -- run again', mname{i});
    b_s1 = struct('i1', steps.i1, 'i2', i2s - 1);
    b_s2 = struct('i1', i2s, 'i2', steps.i2);
    w1 = median(d.omega(win(d, b_s1, 0.6)));
    w2 = median(d.omega(win(d, b_s2, 0.6)));
    % skoky u = s*UA, s*UB jedou vždy ve směru rostoucí theta -> w1, w2 > 0, K > 0
    K = (w2 - w1) / (UB - UA);
    t2s = d.t(i2s);
    w63 = w1 + 0.63 * (w2 - w1);
    k63 = find(d.t >= t2s & d.omega >= w63, 1);
    assert(~isempty(k63), '%s: 63 %% level not reached in step 2 -- run again', mname{i});
    % lineární interpolace mezi vzorky kolem průchodu 63 % (vzorky ~8 ms od sebe)
    t63 = d.t(k63);
    if k63 > 1 && d.omega(k63) ~= d.omega(k63 - 1)
        t63 = d.t(k63 - 1) + (w63 - d.omega(k63 - 1)) * (d.t(k63) - d.t(k63 - 1)) ...
            / (d.omega(k63) - d.omega(k63 - 1));
    end
    tau = max(t63, t2s) - t2s;
    fprintf('RUN B %s: omega(%.1f) = %.0f, omega(%.1f) = %.0f deg/s -> K = %.0f, tau = %.0f ms\n', ...
        mname{i}, UA, w1, UB, w2, K, tau * 1000);

    % kontrola modelem: 1. řád + mrtvé pásmo buzený naměřeným u
    dts = [diff(d.t); 1e-3];                 % skutečné rozestupy vzorků (~8 ms)
    wm = 0; wmod{i} = zeros(size(d.u));
    for k = 1:numel(d.u)
        a = exp(-dts(k) / tau);
        ue = 0; if abs(d.u(k)) > u0(i), ue = d.u(k) - sign(d.u(k)) * u0(i); end   % účinná (effective) střída
        wmod{i}(k) = wm;
        wm = a * wm + s(i) * K * (1 - a) * ue;   % s(i): u > 0 točí ve směru s
    end
    rms = sqrt(mean((wmod{i} - d.omega).^2));   % efektivní hodnota chyby (root mean square)
    fprintf('  model vs measured omega: RMS = %.0f deg/s (span %.0f)\n', rms, max(abs(d.omega)));
    res(i) = struct('K', K, 'tau', tau, 'u0_plus', u0p(i), 'u0_minus', u0m(i), ...
        'CPR', CPRw(i), 'rms', rms);
end

% ---- výpis k vložení do constants.m + uložení ----
fprintf('\n=== RESULTS -- paste into constants.m (section 1b / 1c) ===\n');
for i = mots
    fprintf('%s_K = %.0f; %s_tau = %.3f; %s_u0_plus = %.2f; %s_u0_minus = %.2f;   %% CPR %d, RMS %.0f deg/s\n', ...
        mname{i}, res(i).K, mname{i}, res(i).tau, mname{i}, res(i).u0_plus, mname{i}, ...
        -abs(res(i).u0_minus), res(i).CPR, res(i).rms);
end
meas_date = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm'));   % datum měření (measurement date)
save(fullfile(mer, 'zmer_motory.mat'), 'res', 'mots', 'meas_date');
fprintf('saved %s\n', fullfile(mer, 'zmer_motory.mat'));

% ---- grafy (sloupec = motor) ----
f = figure('Name', 'zmer_motory', 'Visible', 'on', 'Position', [80 80 600*numel(mots) 750]);
nc = numel(mots);
for c = 1:nc
    i = mots(c);
    subplot(3, nc, c);
    plot(dA{i}.t, dA{i}.theta); grid on; ylabel('\theta [deg]');
    title(sprintf('%s  A: probe u = %.2f -> \\Delta\\theta = %+.0f deg', mname{i}, u_probe, dth(i)));
    subplot(3, nc, nc + c);
    plot(dB{i}.t, dB{i}.omega, dB{i}.t, wmod{i}); grid on;
    legend('measured \omega', 'model K,\tau,u_0'); ylabel('\omega [deg/s]');
    title(sprintf('B: K = %.0f deg/s, \\tau = %.0f ms, RMS %.0f deg/s', res(i).K, res(i).tau*1000, res(i).rms));
    subplot(3, nc, 2*nc + c);
    plot(dC{i}.u, dC{i}.omega, '.'); grid on; xlabel('u'); ylabel('\omega [deg/s]');
    title(sprintf('C: static characteristic, u_0+ = %.2f, u_0- = %.2f', u0p(i), u0m(i)));
end
saveas(f, fullfile(mer, 'zmer_motory.png'));
fprintf('DONE\n');

% ================= průběhy povelů (schedules) -- vnořené funkce =================
    function probe_sched()
        % běh A: sonda (probe) u = +u_probe po dobu 0.5 s a návrat V OTEVŘENÉ SMYČCE
        % (u = -u_probe stejně dlouho). Směr motoru ještě není ověřený: při prohozené
        % polaritě by regulátor v uzavřené smyčce rameno roztočil (25. 11. 2026
        % se tak motor kloubu 1 rozjel na -1572 °), proto tady žádná uzavřená smyčka není.
        % 8. 12. 2026: s namontovanými rameny má kloub 1 velkou setrvačnost -- rameno
        % po sondě dobíhá a opačný puls ho jen ubrzdí (skončilo na +92 °). Proto se
        % směr ověří ŽIVĚ ze streamovaných dat: když u > 0 zvýšilo theta u všech
        % motorů, vrátí se ramena uzavřenou smyčkou (return_home), jinak jako dřív
        % jen opačným pulsem v otevřené smyčce.
        home_all();
        setm('enable', 1); setm('u_manual', u_probe);
        hold(0.5);
        setm('u_manual', 0); hold(0.4);
        dlive = live_delta();                            % posun theta od startu [°]
        fprintf('probe: theta moved %s deg (live)\n', mat2str(round(dlive(mots)), 3));
        if all(dlive(mots) > 5)                          % polarita v pořádku
            return_home();
            return
        end
        setm('u_manual', -u_probe);
        hold(0.5);
        setm('u_manual', 0);
        pause(3.0);                                      % značka mezery (gap), u = 0
        setm('enable', 0);
    end

    function d = live_delta()
        % posun (delta) theta od HOME (theta = 0 na začátku sondy) ze živých dat
        % v Data Inspectoru (přicházejí se zpožděním ~0.2-0.5 s -> chvíli počkat)
        d = nan(1, 2);
        pause(0.6);
        r = Simulink.sdi.Run.getLatest;
        if isempty(r), return; end
        for ii = mots
            sg = r.getSignalsByName(['theta' sfx{ii}]);
            if isempty(sg) || isempty(sg(1).Values.Data), continue; end
            v = double(sg(1).Values.Data(:));
            d(ii) = v(end);
        end
    end

    function sweep_sched()
        % běh C: průchod (sweep) úrovněmi us, střídavě +/- (každý motor ve svém směru s)
        home_all();
        setm('enable', 1);
        for kk = 1:numel(us)
            setm('u_manual', s * us(kk));  hold(0.35);
            setm('u_manual', -s * us(kk)); hold(0.35);
        end
        setm('u_manual', 0);
        return_home();
    end

    function steps_sched()
        % běh B: přejezd (drive), doběh (coast), pak dva skoky (steps) UA a UB
        home_all();
        setm('enable', 1);
        setm('u_manual', udrive); hold(t_drive);
        setm('u_manual', 0); hold(0.8);                  % doběh (coast)
        setm('u_manual', s * UA); hold(t1);
        setm('u_manual', s * UB); hold(t2);
        setm('u_manual', 0);
        return_home();
    end

    function home_all()
        % softwarové nulování (HOME) vybraných motorů (a drženého motoru: drží se tam, kde je)
        if hold_other, assignin('base', ['home_cmd' sfx{other}], 1); end
        setm('home_cmd', 1); pause(0.1);
        if hold_other, assignin('base', ['home_cmd' sfx{other}], 0); end
        setm('home_cmd', 0);
    end

    function return_home()
        % návrat (return) do nuly (home): u = 0 po dobu 3 s (tady se záznam ořízne,
        % viz trim_gap), pak kaskáda (MODE 4, profil, kompenzace mrtvého pásma) vrátí
        % ramena na theta = 0. Nejdřív enable = 0: reset -> profil začne v aktuální
        % theta, PI se vynuluje.
        pause(3.0);                                      % značka mezery (gap), u = 0
        setm('enable', 0); pause(0.1);
        setm('MODE', 4, false); setm('PROFILE', 1, false); setm('REF', 0, false); setm('U0C', 1, false);
        setm('enable', 1); pause(2.5);
        setm('enable', 0);
        setm('MODE', 0, false); setm('PROFILE', 0, false); setm('U0C', 0, false);
        setm('u_manual', 0);
    end

% ================= pomocné funkce pro desku (board) -- vnořené =================
    function D = run_board(label, sched, tol)
        % jeden běh na desce: připojení, průběh povelů sched, stop, načtení záznamu;
        % tol = povolená odchylka (tolerance) theta od 0 na konci běhu [°],
        % skalár nebo [M1 M2]
        if nargin < 3, tol = 15; end
        if isscalar(tol), tol = [tol tol]; end
        fprintf('\n--- %s ---\n', label);
        for attempt = 1:2                            % pokus (attempt)
            if ~strcmp(get_param(model, 'SimulationStatus'), 'stopped')
                set_param(model, 'SimulationCommand', 'stop'); pause(1);
            end
            set_param(model, 'SimulationCommand', 'connect');
            set_param(model, 'SimulationCommand', 'start');
            pause(0.3);
            sched();
            set_param(model, 'SimulationCommand', 'stop');
            D = extract();
            % 24. 11. 2026: jednou proběhla celá relace s u = 0 (změny parametrů se
            % na desku nedostaly) -> rozpoznat to a běh jednou zopakovat
            umax = max(cellfun(@(x) max(abs(x.u)), D(mots)));
            if umax >= 0.05, break; end
            fprintf('!! no duty reached the board in this session (max |u| = %.3f) -- %s\n', ...
                umax, string(ifelse(attempt == 1, 'repeating the run', 'giving up')));
            pause(1);
        end
        assert(umax >= 0.05, 'parameter updates did not reach the board twice -- check the connection');
        for ii = mots
            fprintf('%s theta at the end (after return): %+.1f deg\n', mname{ii}, D{ii}.theta(end));
            assert(abs(D{ii}.theta(end)) < tol(ii), ['%s: return to 0 failed (theta %+.1f deg) -- stopping, ' ...
                'put the arm back to the middle by hand before the next attempt'], mname{ii}, D{ii}.theta(end));
        end
        D = trim_gap(D, mots);
    end

    function D = extract()
        % vytáhne (extract) poslední záznam z Data Inspectoru: t, theta, omega, u
        % pro každý vybraný motor (signály M2 mají příponu _2), společná časová osa
        % data přicházejí do Data Inspectoru po dávkách, několik sekund po stopu:
        % počkej ochrannou dobu, pak vyžaduj stejný počet vzorků 3 dotazy po sobě
        ref = ['theta' sfx{mots(1)}];                % referenční signál pro časovou osu
        th = []; n_last = -1; n_same = 0; t_stop = [];
        t0 = tic;
        while toc(t0) < 40
            pause(0.5);
            if isempty(t_stop) && strcmp(get_param(model, 'SimulationStatus'), 'stopped')
                t_stop = toc(t0);
            end
            r = Simulink.sdi.Run.getLatest;
            if isempty(r), continue; end
            sg = r.getSignalsByName(ref);
            if isempty(sg), continue; end
            n = numel(sg(1).Values.Time);
            grace_ok = ~isempty(t_stop) && toc(t0) > t_stop + 4;   % ochranná doba (grace period) uplynula
            if n > 0 && n == n_last && grace_ok
                n_same = n_same + 1;
                if n_same >= 3
                    th = sg(1).Values; break
                end
            else
                n_same = 0;
            end
            n_last = n;
        end
        assert(~isempty(th), 'no %s record arrived', ref);
        D = cell(1, 2);
        t = th.Time - th.Time(1);
        for ii = mots
            D{ii}.t = t;
            for nm = {'theta', 'omega', 'u'}
                sg = r.getSignalsByName([nm{1} sfx{ii}]);
                assert(~isempty(sg), 'signal %s not logged', [nm{1} sfx{ii}]);
                vv = sg(1).Values;
                D{ii}.(nm{1}) = interp1(vv.Time - th.Time(1), double(vv.Data(:)), t, 'previous', 'extrap');
            end
        end
        fprintf('record: %d samples, %.2f s\n', numel(t), t(end));
    end

    function setm(name, val, send)
        % nastaví (set) proměnnou vybraných motorů (name, name_2) a pošle ji na desku;
        % val = skalár (stejná hodnota) nebo [hodnota_M1 hodnota_M2]
        if nargin < 3, send = true; end
        for ii = mots
            vi = val(min(ii, numel(val)));
            assignin('base', [name sfx{ii}], vi);
        end
        if send
            t_up = tic;
            set_param(model, 'SimulationCommand', 'update');
            lat = 0.5 * lat + 0.5 * toc(t_up);   % klouzavý odhad zpoždění (latency) update
        end
    end

    function hold(t)
        % výdrž (hold) hodnoty t sekund: nová hodnota platí až po dalším update,
        % který trvá ~lat -> pauza se o lat zkrátí, aby úsek trval opravdu ~t
        pause(max(0.02, t - lat));
    end
end

function off = stream_only(model, keep)
% nechá streamovat do Data Inspectoru jen signály (čáry) se jmény keep, ostatní
% vypne; vrací seznam vypnutých {blok, port} pro pozdější obnovení
is = get_param(model, 'InstrumentedSignals');
off = cell(0, 2);
for k = 1:is.Count
    sg = is.get(k);
    blk = sg.BlockPath.getBlock(1);
    ph = get_param(blk, 'PortHandles');
    nm = get_param(get_param(ph.Outport(sg.OutputPortIndex), 'Line'), 'Name');
    if ~ismember(nm, keep), off(end+1, :) = {blk, sg.OutputPortIndex}; end %#ok<AGROW>
end
for k = 1:size(off, 1)
    Simulink.sdi.markSignalForStreaming(off{k, 1}, off{k, 2}, 'off');
end
fprintf('streaming %d signals (%s), %d switched off for the measurement\n', ...
    numel(keep), strjoin(keep, ', '), size(off, 1));
end

function safe_off(model, offList)
% bezpečné vypnutí (safe off): u = 0, enable = 0 u obou motorů, stop -- volá se vždy
% na konci; pak obnoví streamování signálů vypnutých funkcí stream_only
try
    for sx = {'', '_2'}
        assignin('base', ['u_manual' sx{1}], 0);
        assignin('base', ['enable' sx{1}], 0);
        assignin('base', ['MODE' sx{1}], 0);
        assignin('base', ['U0C' sx{1}], 0);
    end
    if bdIsLoaded(model) && strcmp(get_param(model, 'SimulationStatus'), 'external')
        set_param(model, 'SimulationCommand', 'update');
        pause(0.2);
        set_param(model, 'SimulationCommand', 'stop');
    end
catch
end
try
    if nargin > 1 && bdIsLoaded(model) && ~isempty(offList)

        for k = 1:size(offList, 1)
            Simulink.sdi.markSignalForStreaming(offList{k, 1}, offList{k, 2}, 'on');
        end
        set_param(model, 'Dirty', 'off');     % výběr je zase stejný jako v uloženém modelu (start: assert Dirty off)
    end
catch
end
end

% ================= pomocné funkce vyhodnocení =================
function D = trim_gap(D, mots)
% ořízne (trim) záznamy na první mezeře (gap) s u = 0 (u všech vybraných motorů)
% delší než 2.4 s po první nenulové střídě (následující návrat do 0 se neměří)
t = D{mots(1)}.t;
z = true(size(t));                           % vzorky s nulovou (zero) střídou u všech motorů
for i = mots, z = z & abs(D{i}.u) < 1e-3; end
i0 = find(~z, 1);
if isempty(i0), return; end
% podle času (logované vzorky jsou ~8 ms od sebe, ne 1 ms)
icut = [];                                   % index řezu (cut)
k = i0;
while k <= numel(z)
    if z(k)
        j = k;
        while j < numel(z) && z(j + 1), j = j + 1; end
        if t(j) - t(k) > 2.4, icut = k; break; end
        k = j + 1;
    else
        k = k + 1;
    end
end
if isempty(icut), return; end
for i = mots
    for nm = {'t', 'theta', 'omega', 'u'}
        D{i}.(nm{1}) = D{i}.(nm{1})(1:icut);
    end
end
fprintf('record cut at %.2f s (return to 0 not analysed)\n', t(icut));
end

function blk = ublocks(d, u_min)
% souvislé bloky (blocks), kde |u| > u_min; .t jen pro výpis, vyhodnocení používá i1/i2
on = abs(d.u) > u_min;
d_on = diff([false; on; false]);
i1 = find(d_on == 1); i2 = find(d_on == -1) - 1;
blk = struct('t', num2cell([d.t(i1) d.t(i2)], 2), 'i1', num2cell(i1), 'i2', num2cell(i2));
end

function idx = win(~, b, frac)
% okno (window): ustálená poslední část `frac` bloku u
idx = b.i1 + ceil((1 - frac) * (b.i2 - b.i1)) : b.i2;
end

function [u0p, u0m] = deadband_from(d, us, sgn)
% mrtvé pásmo (dead band) z běhu C: pro každou zadanou úroveň najdi její +- okna
% v záznamu u (těsná shoda: použité u se rovná zadanému), vezmi ustálený konec.
% u = sgn*us točí vždy ve směru rostoucí theta (omega > 0), u = -sgn*us opačně.
u0p = nan; u0m = nan;
wpos = nan(size(us)); wneg = nan(size(us));  % rychlosti pro kladný (positive) a záporný (negative) směr
for i = 1:numel(us)
    mP = abs(d.u - sgn * us(i)) < 0.005;
    mM = abs(d.u + sgn * us(i)) < 0.005;
    wpos(i) = tail_median(d, mP);
    wneg(i) = tail_median(d, mM);
    if isnan(u0p) && wpos(i) > 10, u0p = midpoint(us, i); end
    if isnan(u0m) && wneg(i) < -10, u0m = -midpoint(us, i); end
end
if isnan(u0p) || isnan(u0m)
    fprintf('DEBUG run C: u min %.3f max %.3f; omega min %.0f max %.0f\n', ...
        min(d.u), max(d.u), min(d.omega), max(d.omega));
    for i = 1:numel(us)
        fprintf('  level +/-%.2f: omega + %6.0f, omega - %6.0f deg/s\n', us(i), wpos(i), wneg(i));
    end
end
if isnan(u0p), u0p = us(end) + 0.02; fprintf('note: no + motion up to u=%.2f\n', us(end)); end
if isnan(u0m), u0m = -(us(end) + 0.02); fprintf('note: no - motion up to u=%.2f\n', us(end)); end
% u0p/u0m výše patří ke směru theta; pro sgn = -1 je kladný směr theta záporné u
if sgn < 0, [u0p, u0m] = deal(-u0m, -u0p); end
end

function u0 = midpoint(us, i)
% střed (midpoint): mrtvé pásmo leží mezi poslední stojící úrovní a první pohyblivou
if i == 1, u0 = us(1) / 2; else, u0 = (us(i-1) + us(i)) / 2; end
end

function wm = tail_median(d, m)
% rychlost na konci (tail) úseku vybraného maskou m: sklon (slope) theta, ne medián
% omega -- omega je kvantovaná po ~18 °/s a pomalý pohyb s rameny (~20 °/s) by
% medián ukázal jako 0 nebo 18 (8. 12. 2026)
idx = find(m);
if numel(idx) < 20, wm = 0; return; end
brk = find(diff(idx) > 1, 1);                % první přerušení (break) úseku
if isempty(brk), run = idx; else, run = idx(brk+1:end); end
n = numel(run);
k1 = max(1, n - round(0.4 * n));
seg = run(k1:n);
if numel(seg) < 3, wm = 0; return; end
p = polyfit(d.t(seg), d.theta(seg), 1);
wm = p(1);
end

function v = ifelse(c, a, b)
% podmíněný výraz (if-else) v jednom řádku
if c, v = a; else, v = b; end
end
