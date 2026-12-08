%% constants.m – parametry SCARA (kloub 1 = motor M1, kloub 2 = motor M2)
%
%  Co dělá:   Načte do pracovního prostoru všechny parametry, které potřebují
%             scara_sw_test.slx (jen kloub 1) a scara_hw_2m.slx (M1 + M2):
%             - fyzikální model ramen SCARA (délka 15 cm, plast ABS)
%             - model DC motoru GA25-370 + převodovka + enkodér (z CV3/CV4, bez vůle)
%             - softwarové a mechanické limity úhlu
%               (M1 = kloub 1, základna: -120° až +120°, 16bitový čítač TIM1;
%                M2 = kloub 2, konec ramene: ±180° kvůli kabelům serva, 32bitový čítač TIM2)
%             - parametry regulátorů (P, PD, PID, kaskáda, relé)
%
%  Pojmenování: proměnné bez přípony patří M1 (stejná jména jako v cv4_hotovy.slx),
%             proměnné s příponou _2 patří M2 (např. MODE_2, REF_2, enable_2).
%             M1_* / M2_* = naměřené (identifikované) hodnoty motoru.
%             Společné pro oba motory: Ts, u_max, N, stall_u, stall_w, stall_t.
%  Pozn.:     26. 11. 2026 prohozeno označení motorů, aby odpovídalo kloubům:
%             M1 = motor kloubu 1 (dříve "M2"), M2 = motor kloubu 2 (dříve "M1").
%             scara_hw_test.slx (jednoosý) je zastaralý – používej scara_hw_2m.slx.
%
%  Spuštění:  Spusť tento skript (F5) před simulací
%             (volá se také automaticky z PreLoadFcn / InitFcn modelů).
% -------------------------------------------------------------------------

Ts = 1e-3;                 % [s] Perioda vzorkování (1 ms, stejně jako CV1–CV6)

%% 1. Fyzikální parametry ramene SCARA (15 cm, ABS) – obě ramena stejná
L_arm   = 0.15;            % [m] Délka (length) ramene (arm) SCARA (15 cm)
w_arm   = 0.025;           % [m] Efektivní šířka (width) průřezu ramene (2,5 cm)
h_arm   = 0.008;           % [m] Efektivní tloušťka/výška (height) ramene (8 mm)
rho_ABS = 1040;            % [kg/m^3] Hustota (rho) plastu ABS (~1,04 g/cm^3)
infill  = 0.50;            % [-] Efektivní výplň 3D tisku (infill), 0,5 = 50 %, 1,0 = plné

% Hmotnost a moment setrvačnosti ramene k ose kloubu (tyč otočná na jednom konci)
V_arm   = L_arm * w_arm * h_arm;                              % [m^3] Geometrický objem (volume)
m_arm   = rho_ABS * V_arm * infill;                           % [kg] Hmotnost (mass) ramene (~15,6 g)
J_arm   = (1/3) * m_arm * L_arm^2 + (1/12) * m_arm * w_arm^2; % [kg*m^2] Moment setrvačnosti (J) ramene
% Pozn.: rameno 2 má stejnou délku, proto se pro M2 počítá se stejným J_arm.
% (Zatížení kloubu 1 ramenem 2 a motorem M2 zde zatím není zahrnuto.)

%% 1b. Motor M1 (kloub 1 = základna, TB6612 kanál B) – ZATÍM NEZMĚŘENO
% Zapojení: PWMB = PB7 (TIM4_CH2), BIN1 = PB0 (A3), BIN2 = PB1 (CN10 pin 24),
%           enkodér PA8/PA9 (D7/D8, TIM1 – jen 16bitový čítač).
% CPR změřeno ručně (25. 11. 2026). K, tau a u0 jsou zatím převzaté z měření
% motoru M2 (stejný typ GA25-370) – po měření (zmer_motory.m) přepsat.
M1_CPR       = 1975;       % [pulzy/ot] Kvadraturní pulzy na otáčku výstupní hřídele (counts per revolution)
M1_K         = 456; %774;        % [°/s na jednotku střídy] Ustálené zesílení rychlosti (ZATÍM z M2)
M1_tau       = 0.096; %0.034;      % [s] Mechanická časová konstanta (ZATÍM z M2)
M1_u0_plus   = 0.16;       % [-] Mrtvé pásmo pro u > 0 (ZATÍM z M2)
M1_u0_minus  = -0.18;      % [-] Mrtvé pásmo pro u < 0 (ZATÍM z M2)
M1_u0        = (abs(M1_u0_plus) + abs(M1_u0_minus)) / 2;   % [-] 0,08
% Kloub 1 má rozsah ±120° (mechanický doraz ±125°). 16bitový čítač TIM1
% (int16: ±32 767 kroků, asi ±16,6 otáčky) na to stačí s velkou rezervou.
M1_theta_min = -120;       % [°] Softwarový limit CCW
M1_theta_max = +120;       % [°] Softwarový limit CW

%% 1c. Motor M2 (kloub 2 = konec ramene, TB6612 kanál A) – identifikace 24. 11. 2026
% Změřeno na desce skriptem cvika/CV4/rychla_cesta/zmer_motor.m (verze pro SCARA:
% pohyb v rozsahu +-105°, po každém běhu návrat do 0 v uzavřené smyčce):
%   běh B: skoky v otevřené smyčce u = 0,2 -> 118 °/s, u = 0,4 -> 273 °/s
%   kontrola modelem (1. řád + mrtvé pásmo): RMS 21 °/s při rozsahu 273 °/s
% CPR změřeno ručně: 20 otáček výstupní hřídele, stav čítače / 20.
% Zapojení: PWMA = PB6 (TIM4_CH1, D10), AIN1 = PB10, AIN2 = PC7,
%           enkodér PA0/PA1 (A0/A1, TIM2, 32bitový čítač).
M2_CPR       = 1976;       % [pulzy/ot] Kvadraturní pulzy na otáčku výstupní hřídele (counts per revolution)
M2_K         = 820; %774;        % [°/s na jednotku střídy] Ustálené zesílení rychlosti
M2_tau       = 0.05; %0.034;      % [s] Mechanická časová konstanta (náběh na 63 %, skok 0,2 -> 0,4)
M2_u0_plus   = 0.08;       % [-] Statické mrtvé pásmo pro u > 0 (střída rozjezdu)
M2_u0_minus  = -0.08;      % [-] Statické mrtvé pásmo pro u < 0
M2_u0        = (abs(M2_u0_plus) + abs(M2_u0_minus)) / 2;   % [-] 0,08
% Kloub 2 nemá mechanický doraz, ale kabely serva SG90 (vedou přes kloub 2) by se
% při otáčení o víc než půl otáčky na každou stranu namotaly -> limit ±180°
% (8. 12. 2026). 32bitový čítač TIM2 by sám zvládl ~±1 milion otáček.
M2_theta_min = -180;       % [°] Softwarový limit CCW (kabely serva)
M2_theta_max = +180;       % [°] Softwarový limit CW (kabely serva)

%% 1d. Geometrie pro 3D model (scara_mb.slx) a kinematiku (scara_fk.m, scara_ik.m)
% Zatím jednoduché tvary (kvádry, válec); po exportu z Inventoru nahradit hodnotami z CAD.
% Konvence úhlů kloubů (q): q = 0 -> rameno míří podél osy +x, kladný úhel = proti
% směru hodinových ručiček při pohledu shora (kolem osy +z); q2 je úhel ramene 2
% vůči rameni 1. Převod z úhlu motoru: q = kin_dir * theta + kin_off.
% !! Směr (kin_dir) a nulu (kin_off) ověřit na skutečném robotu (porovnat s 3D modelem).
L1        = L_arm;         % [m] Vzdálenost os kloubu 1 a kloubu 2 (length 1)
L2        = L_arm;         % [m] Vzdálenost osy kloubu 2 a špičky / fixy (length 2)
kin_dir_1 = +1;            % [-] Směr (direction) kloubu 1: q1 = kin_dir_1 * theta + kin_off_1
kin_dir_2 = +1;            % [-] Směr (direction) kloubu 2: q2 = kin_dir_2 * theta_2 + kin_off_2
kin_off_1 = 0;             % [°] Posun nuly (offset) kloubu 1
kin_off_2 = 0;             % [°] Posun nuly (offset) kloubu 2
m_mot     = 0.10;          % [kg] Hmotnost (mass) motoru GA25-370 s převodovkou (odhad, zvážit)
d_mot     = 0.025;         % [m] Průměr (diameter) motoru
l_mot     = 0.065;         % [m] Délka (length) motoru s převodovkou
base_xy   = 0.12;          % [m] Půdorys základny (base) – čtverec
base_h    = 0.06;          % [m] Výška (height) základny – kloub 1 je na její horní ploše
% 3D model z CAD (scara_mb_cad.slx): přehrávání (prehraj_beh) / živé zrcadlení (zrcadlo_live)
MB_LIVE     = 0;           % [-] Zdroj úhlů: 0 = záznam mb_in (přehrávání), 1 = živě z běžícího modelu desky
mb_tc       = 0.005;       % [s] Časová konstanta (time constant) vyhlazení vstupu kloubů (živě se nastaví 0.05)
mb_live_src = 'scara_hw_2m';  % Živé zrcadlení čte běh, jehož název obsahuje tento text (source)

%% 2. Enkodér, limity úhlu a ochrana driveru (CV3)
PPR        = 11;           % [pulzy/ot] Pulzy na otáčku hřídele motoru v jednom kanálu (pulses per revolution)
gear_ratio = 45;           % [-] Jmenovitý převodový poměr (gear ratio) (~1:45)

% --- M1 ---
CPR        = M1_CPR;       % [pulzy/ot] Kvadraturní pulzy na otáčku výstupní hřídele (counts per revolution, 4 * PPR * i)
i_gear     = CPR / (4 * PPR); % [-] Přesný převodový poměr (gear) z CPR (~44,9)
enc_sign   = +1;           % [-] Znaménko (sign) směru enkodéru (+1: CW zvyšuje čítač)

% Limity úhlu M1: celkový rozsah 240° (-120° až +120° kolem výchozí polohy 0°)
% Pozn.: rozsah [-120, +120] drží výchozí polohu (0°) uprostřed pracovního
% prostoru, takže rameno při t = 0 nestartuje na aktivním koncovém spínači.
theta_min      = M1_theta_min; % [°] Softwarový limit CCW (-120°)
theta_max      = M1_theta_max; % [°] Softwarový limit CW (+120°)
theta_mech_min = theta_min - 5; % [°] Mechanický (mechanical) doraz CCW (-125°, 5° rezerva na doběh)
theta_mech_max = theta_max + 5; % [°] Mechanický (mechanical) doraz CW (+125°, 5° rezerva na doběh)

% --- M2 ---
CPR_2       = M2_CPR;          % [pulzy/ot] Kvadraturní pulzy na otáčku (counts per revolution)
i_gear_2    = CPR_2 / (4 * PPR); % [-] Přesný převodový poměr (gear) z CPR
enc_sign_2  = +1;              % [-] Znaménko (sign) směru enkodéru (+1: CW zvyšuje čítač)
% Limity úhlu M2: ±180° kolem výchozí polohy 0° (kabely serva se nenamotají)
theta_min_2 = M2_theta_min;    % [°] Softwarový limit CCW (-180°)
theta_max_2 = M2_theta_max;    % [°] Softwarový limit CW (+180°)

% Strop střídy driveru TB6612FNG a hlídač zaseknutí (stall) – společné pro M1 i M2
u_max   = 0.60;            % [-] Nejvyšší (max) střída PWM (60 % -> ~1,0 A trvale)
N       = 10;              % [-] Okno filtru rychlosti (počet vzorků) pro hlídač zaseknutí
stall_u = 0.30;            % [-] Hlídač zaseknutí (stall): |u| > stall_u ...
stall_w = 5;               % [°/s] ... a |omega| < stall_w ...
stall_t = 0.5;             % [s] ... déle než stall_t -> sepne západka zaseknutí

%% 3. Model DC motoru (GA25-370 + rameno 15 cm z ABS, vodorovná rovina, bez vůle)
% Základní parametry motoru (z identifikace na stanici v CV3/CV4)
V_M       = 12.0;          % [V] Napájecí napětí motoru (voltage, motor)
R_mot     = 6.7;           % [Ohm] Odpor vinutí motoru (resistance, motor) (03_znalosti_03, odd. 1.5)
R_drv     = 0.5;           % [Ohm] Odpor H-můstku TB6612FNG (resistance, driver)
R_tot     = R_mot + R_drv; % [Ohm] Celkový (total) odpor smyčky (7,2 Ohm)

% --- M1 ---
K         = M1_K;          % [°/s na jednotku střídy] Ustálené zesílení rychlosti (dříve 791)
tau_motor = M1_tau;        % [s] Základní mechanická časová konstanta motoru (dříve 0,035)
u0        = M1_u0;         % [-] Mrtvé pásmo střídy (suché Coulombovo tření v převodovce, dříve 0,07)

% Vliv setrvačnosti ramene 15 cm z ABS na mechanickou časovou konstantu tau:
% Podle 03_znalosti_03 (rov. 4): tau = J_out / b_eq_out, kde elektromagnetické
% tlumení přepočtené na výstupní hřídel je b_eq_out = i^2 * (kt * ke) / R_tot.
ke_mot    = V_M / (i_gear * (K * pi / 180));      % [V*s/rad] Konstanta indukovaného napětí / momentu motoru (back-EMF constant)
b_eq_out  = (i_gear^2) * (ke_mot^2) / R_tot;      % [N*m*s/rad] Ekvivalentní (equivalent) tlumení přepočtené na výstup (output)
d_tau_arm = J_arm / b_eq_out;                     % [s] Přírůstek (delta) časové konstanty vlivem ramene (arm)
tau       = tau_motor + d_tau_arm;                % [s] Celková časová konstanta (motor + rameno)

% --- M2 (stejný výpočet, rameno stejné délky) ---
K_2         = M2_K;
tau_motor_2 = M2_tau;
u0_2        = M2_u0;
ke_mot_2    = V_M / (i_gear_2 * (K_2 * pi / 180));
b_eq_out_2  = (i_gear_2^2) * (ke_mot_2^2) / R_tot;
d_tau_arm_2 = J_arm / b_eq_out_2;
tau_2       = tau_motor_2 + d_tau_arm_2;

%% 4. Návrh regulátorů (Znalosti 04, naladěno pro motor + rameno SCARA)
zeta_P = 1.0;                                     % Kritické tlumení (zeta) -> bez překmitu
wn     = 40;  zeta = 1.0;                         % PD/PID: vlastní frekvence (omega_n) a tlumení (zeta = 1 -> bez překmitu)

% --- M1 ---
Kp_P   = 1 / (4 * zeta_P^2 * tau * K);            % Zesílení P regulátoru polohy
Kp_PD  = wn^2 * tau / K;                          % Proporcionální zesílení PD
Kd_PD  = (2 * zeta * wn * tau - 1) / K;           % Derivační zesílení PD
Ki_PID = Kp_PD / (10 / wn);                       % Integrační zesílení PID (Ti = 10/wn)
tau_cl = tau / 4;                                 % Časová konstanta vnitřní PI smyčky rychlosti v uzavřené smyčce (closed loop)
Kv     = tau / (K * tau_cl);                      % Proporcionální zesílení vnitřní PI smyčky rychlosti (velocity)
Kiv    = Kv / tau;                                % Integrační zesílení vnitřní PI smyčky rychlosti (vykrácení pólu)

% --- M2 ---
Kp_P_2   = 1 / (4 * zeta_P^2 * tau_2 * K_2);
Kp_PD_2  = wn^2 * tau_2 / K_2;
Kd_PD_2  = (2 * zeta * wn * tau_2 - 1) / K_2;
Ki_PID_2 = Kp_PD_2 / (10 / wn);
tau_cl_2 = tau_2 / 4;
Kv_2     = tau_2 / (K_2 * tau_cl_2);
Kiv_2    = Kv_2 / tau_2;

%% 5. Režim regulátoru a parametry simulace (stejná jména jako v cv4_hotovy.slx)
% --- M1 ---
MODE    = 4;               % Režim (mode): 0 ruční u_manual, 1 P, 2 PD, 3 PID, 4 kaskáda, 5 relé, 6 vlastní regulátor
REF     = 90;              % [°] Žádaný úhel kloubu 1 (reference), v rozsahu -120° .. +120°
PROFILE = 1;               % 1 = lichoběžníkový rychlostní profil (profile), 0 = skok žádané hodnoty
VMAX    = round(0.6 * K * (u_max - u0));   % [°/s] Nejvyšší (max) rychlost (velocity) profilu
AMAX    = round(VMAX / (3 * tau), -1);     % [°/s^2] Nejvyšší (max) zrychlení (acceleration) profilu
KP      = Kp_P;            % Zesílení P (MODE 1–3)
KI      = Ki_PID;          % Zesílení I (MODE 3)
KD      = Kd_PD;           % Zesílení D (MODE 2, 3)
D_MEAS  = 1;               % 1 = derivace z měřené veličiny (measurement, -omega_c), 0 = derivace z odchylky
AW      = 1;               % 1 = zapnutý anti-windup (zastavení integrace v saturaci)
KPOS    = 12;              % [1/s] Vnější P zesílení kaskády pro polohu (position): omega_ref = KPOS * e
KV      = Kv;              % Vnitřní P zesílení rychlosti (velocity) v kaskádě
KIV     = Kiv;             % Vnitřní I zesílení rychlosti (integral, velocity) v kaskádě
FF      = 1;               % 1 = dopředná vazba (feedforward) rychlosti/střídy v kaskádě
RELAY_D = 0.4;             % Amplituda relé (relay, MODE 5, Ziegler–Nichols)
FB_SIGN = -1;              % Znaménko (sign) zpětné vazby (feedback): e = r + FB_SIGN * theta
N_CTRL  = 10;              % Okno odhadu rychlosti pro regulátor (controller), 1..50 vzorků
DIV     = 1;               % Dělitel (divider) periody regulátoru (T_ctrl = DIV * Ts)
DIST    = 0;               % Porucha (disturbance) přičtená ke střídě u
U0C     = 1;               % 1 = zapnutá kompenzace mrtvého pásma (u0 compensation)
REF_SRC = 0;               % Zdroj (source) žádané hodnoty v scara_hw_2m: 0 = konstanta REF (jed_na_bod), 1 = testovací signál

% --- M2 (význam stejný jako u M1) ---
MODE_2    = 4;
REF_2     = 0;             % [°] Žádaný úhel kloubu 2, v rozsahu -180° .. +180°
PROFILE_2 = 1;
VMAX_2    = round(0.6 * K_2 * (u_max - u0_2));
AMAX_2    = round(VMAX_2 / (3 * tau_2), -1);
KP_2      = Kp_P_2;
KI_2      = Ki_PID_2;
KD_2      = Kd_PD_2;
D_MEAS_2  = 1;
AW_2      = 1;
KPOS_2    = 12;
KV_2      = Kv_2;
KIV_2     = Kiv_2;
FF_2      = 1;
RELAY_D_2 = 0.4;
FB_SIGN_2 = -1;
N_CTRL_2  = 10;
DIV_2     = 1;
DIST_2    = 0;
U0C_2     = 1;
REF_SRC_2 = 0;

% Ovládací proměnné panelu / za běhu (enable = 1, aby SW simulace hned běžela;
% modely pro desku si v PreLoadFcn nastaví enable = 0, enable_2 = 0)
u_manual       = 0;    u_manual_2       = 0;
enable         = 1;    enable_2         = 1;
brake_at_limit = 1;    brake_at_limit_2 = 1;
home_cmd       = 0;    home_cmd_2       = 0;
stall_reset    = 0;    stall_reset_2    = 0;

%% 6. Servo SG90 – zvedání fixy (TIM3 CH1, PB4 = D5, 50 Hz, šířka impulsu v µs)
% Zapojení: hnědý = GND (společná s Nucleem), červený = +5 V (vlastní zdroj),
% oranžový = signál PB4 (D5). Polohy najdi ručně funkcí servo_test, pak zapiš sem.
servo_min_us  = 1000;       % [µs] Nejkratší povolený impuls (minimum) – ochrana serva
servo_max_us  = 1950;      % [µs] Nejdelší povolený impuls (maximum)
servo_up_us   = 1950;      % [µs] Poloha „fixa nahoře“ (up) – změřeno servo_test
servo_down_us = 1600;      % [µs] Poloha „fixa dole“ (down) – změřeno servo_test
PEN           = 1;         % [-] Fixa (pen): 1 = nahoře, 0 = dole (platí při SERVO_MAN = 0)
SERVO_MAN     = 0;         % [-] Ruční režim (manual): 1 = servo na servo_us, 0 = podle PEN (po startu fixa nahoře)
servo_us      = 1950;      % [µs] Ruční poloha serva (servo_test, posuvník na panelu)

% Struktura pro kinematiku (scara_fk / scara_ik / jed_na_bod / prehraj_beh)
scara_kin = struct('L1', L1, 'L2', L2, 'dir', [kin_dir_1 kin_dir_2], ...
    'off', [kin_off_1 kin_off_2], 'lim1', [theta_min theta_max], 'lim2', [theta_min_2 theta_max_2]);

fprintf('\n--- constants.m (SCARA: M1 + M2) ---\n');
fprintf('Arm (ABS):     L = %.0f cm, m = %.1f g, J_arm = %.2e kg*m^2\n', ...
        L_arm*100, m_arm*1000, J_arm);
fprintf('M1 motor+arm:  K = %.0f deg/s, tau = %.2f ms (motor %.1f + arm %.2f), u0 = %.3f, CPR = %d\n', ...
        K, tau*1e3, tau_motor*1e3, d_tau_arm*1e3, u0, CPR);
fprintf('M2 motor+arm:  K = %.0f deg/s, tau = %.2f ms (motor %.1f + arm %.2f), u0 = %.3f, CPR = %d\n', ...
        K_2, tau_2*1e3, tau_motor_2*1e3, d_tau_arm_2*1e3, u0_2, CPR_2);
fprintf('Limits:        M1 [%+d°, %+d°] (mech [%+d°, %+d°], 16-bit TIM1) | M2 [%+d°, %+d°] (servo cables, 32-bit TIM2)\n', ...
        theta_min, theta_max, theta_mech_min, theta_mech_max, theta_min_2, theta_max_2);
fprintf('Cascade M1:    KPOS = %g, KV = %.5f, KIV = %.4f | VMAX = %g deg/s, AMAX = %g deg/s^2\n', ...
        KPOS, KV, KIV, VMAX, AMAX);
fprintf('Cascade M2:    KPOS = %g, KV = %.5f, KIV = %.4f | VMAX = %g deg/s, AMAX = %g deg/s^2\n', ...
        KPOS_2, KV_2, KIV_2, VMAX_2, AMAX_2);
fprintf('Default run:   M1 MODE %d, REF %+g° | M2 MODE %d, REF %+g° | enable %d / %d\n', ...
        MODE, REF, MODE_2, REF_2, enable, enable_2);
fprintf('-------------------------------------------------\n\n');
