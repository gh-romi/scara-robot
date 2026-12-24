function make_scara_mb_cad
%MAKE_SCARA_MB_CAD  Postaví scara_mb_cad.slx: 3D model SCARA z dílů CAD (Simscape Multibody).
%
%   make_scara_mb_cad    % přepíše scara_mb_cad.slx (záloha: scara_mb_cad_zaloha.slx)
%
%   Díly: cad/parts/*.step + cad/parts/parts.csv (poloha každého dílu v sestavě).
%   Vytvořeno z cad/SCARA_robot.stp (export z Inventoru) skriptem cad/step_split.py:
%       python -I cad/step_split.py cad/SCARA_robot.stp <výstupní složka>
%   Po změně CAD: znovu rozřezat, zkopírovat potřebné díly do cad/parts a spustit tuto funkci.
%
%   Osy kloubů a délky ramen se počítají z CAD: osa kloubu 1 = střed naboj_1,
%   kloub 2 = střed naboj_2, špička = hrot Fixa_1 (2 mm pod jejím počátkem).
%   Vstupy th1, th2 [°] = úhly motorů M1, M2 (theta, theta_2), q = kin_dir*th + kin_off,
%   q = 0 -> rameno míří podél +x souřadnic sestavy. Výstupy tip_x, tip_y [m] =
%   poloha hrotu fixy vůči ose kloubu 1 (stejně jako scara_fk).
% -------------------------------------------------------------------------
proj = fileparts(fileparts(mfilename('fullpath')));   % kořen projektu (skript je v podsložce)
mdir = fullfile(proj, 'vizualizace');                          % sem se ukládá model
cd(proj);
m = 'scara_mb_cad';
evalin('base', 'run(''constants.m'')');
pdir = fullfile('cad', 'parts');

% ---- polohy dílů z CSV (mm, souřadnice sestavy, z nahoru) ----
C = readtable(fullfile(pdir, 'parts.csv'), 'TextType', 'char');
T = containers.Map;
for i = 1:height(C)
    r = C{i, 3:14};
    T(C.instance{i}) = [reshape(r, 4, 3)'; 0 0 0 1];
end
P1 = T('naboj_1'); P1 = P1(1:3, 4);                % osa kloubu 1
P2 = T('naboj_2'); P2 = P2(1:3, 4);                % osa kloubu 2
Tf = T('Fixa_1'); tip = Tf * [0; 0; -2; 1]; tip = tip(1:3);   % hrot fixy
q1c = atan2d(P2(2) - P1(2), P2(1) - P1(1));         % úhel kloubu 1 v póze CAD
q2c = atan2d(tip(2) - P2(2), tip(1) - P2(1)) - q1c; % úhel kloubu 2 v póze CAD
L1c = hypot(P2(1) - P1(1), P2(2) - P1(2)); L2c = hypot(tip(1) - P2(1), tip(2) - P2(2));
fprintf('CAD: L1 = %.2f mm, L2 = %.2f mm, CAD pose q1 = %.2f deg, q2 = %.2f deg, pen tip z = %.1f mm\n', ...
    L1c, L2c, q1c, q2c, tip(3));

Rz = @(a) [cosd(a) -sind(a) 0 0; sind(a) cosd(a) 0 0; 0 0 1 0; 0 0 0 1];
Tr = @(p) [eye(3) p(:); 0 0 0 1];
F1c = Tr(P1) * Rz(q1c);                             % rámec ramene 1 v póze CAD
F2c = Tr(P2) * Rz(q1c + q2c);                       % rámec ramene 2 v póze CAD

% skupiny dílů: pevné / rameno 1 / rameno 2  {díl, barva, hmotnost (prázdná = hustota)}
% Motory GA25-370 (schované v ramenech), šrouby a matice se nevykreslují; hmotnost
% motoru M2 (nese ho rameno 1) je v modelu jako bodová hmotnost (Inertia blok).
pr = 'rho_ABS*infill';
fixed = {'stojan_1', [0.55 0.55 0.6], ''; 'rameno0_1', [0.2 0.45 0.85], ''; ...
    'deska_1', [0.3 0.3 0.3], ''};
link1 = {'naboj_1', [0.3 0.3 0.3], ''; 'rameno1_1', [0.2 0.45 0.85], ''; ...
    'deska_2', [0.3 0.3 0.3], ''};
z_mot2 = 116.5;                                      % [mm] výška těžiště motoru M2 (střed jeho těla v CAD)
link2 = {'naboj_2', [0.3 0.3 0.3], ''; 'rameno2_1', [0.95 0.55 0.15], ''; ...
    'Fixa_1', [0.1 0.1 0.1], '0.010'; 'krouzek_1', [0.3 0.3 0.3], ''; ...
    'SG90SG90_Micro_Servo_9g_Tower_Pro_1_1', [0.2 0.3 0.9], '0.009'; ...
    'rameno_servaSG90_Micro_Servo_9g_Tower_Pr_1', [0.95 0.95 0.95], ''};

if bdIsLoaded(m), close_system(m, 0); end
mf = fullfile(mdir, [m '.slx']);
if isfile(mf), copyfile(mf, fullfile(mdir, [m '_zaloha.slx'])); delete(mf); end
new_system(m);
y = 0;                                               % rozmístění bloků v diagramu

    function h = blk(lib, name, p, varargin)
        h = add_block(lib, [m '/' name], 'Position', p, varargin{:});
    end
    function h = port(b, side, i)
        ph = get_param(b, 'PortHandles'); h = ph.(side)(i);
    end
    function c(h1, s1, i1, h2, s2, i2)
        add_line(m, port(h1, s1, i1), port(h2, s2, i2), 'autorouting', 'on');
    end
    function rt = rigidT(name, x, M)                 % Rigid Transform z matice 4x4 (mm)
        rt = blk('sm_lib/Frames and Transforms/Rigid Transform', name, [x y x + 50 y + 40], ...
            'RotationMethod', 'RotationMatrix', 'RotationMatrix', mat2str(M(1:3, 1:3), 12), ...
            'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', mat2str(M(1:3, 4)', 12), ...
            'TranslationCartesianOffsetUnits', 'mm');
    end
    function parts(frame, Fc, list, x0)              % díly skupiny připojené k rámci frame
        for kk = 1:size(list, 1)
            nm = list{kk, 1};
            rt = rigidT(['RT ' nm], x0, Fc \ T(nm));
            args = {'ExtGeomFileName', fullfile(pdir, [nm '.step']), 'ExtGeomFileUnits', 'mm', ...
                'InertiaType', 'CalculateFromGeometry', 'GraphicDiffuseColor', mat2str(list{kk, 2})};
            if isempty(list{kk, 3})
                args = [args, {'BasedOnType', 'Density', 'Density', pr}]; %#ok<AGROW>
            else
                args = [args, {'BasedOnType', 'Mass', 'Mass', list{kk, 3}}]; %#ok<AGROW>
            end
            fs = blk('sm_lib/Body Elements/File Solid', nm, [x0 + 100 y x0 + 150 y + 40], args{:});
            c(frame, 'RConn', 1, rt, 'LConn', 1); c(rt, 'RConn', 1, fs, 'RConn', 1);
            y = y + 70;
        end
    end

% ---- svět a pevné díly ----
W  = blk('sm_lib/Frames and Transforms/World Frame', 'World', [40 0 80 40]);
MC = blk('sm_lib/Utilities/Mechanism Configuration', 'Mechanism Configuration', [40 80 80 120]);
SC = blk('nesl_utility/Solver Configuration', 'Solver Configuration', [40 160 80 200]);
c(W, 'RConn', 1, MC, 'RConn', 1); c(W, 'RConn', 1, SC, 'RConn', 1);
parts(W, eye(4), fixed, 160);

% ---- kloub 1 + rameno 1 ----
y = y + 40;
B1 = rigidT('J1 axis', 160, Tr(P1));
c(W, 'RConn', 1, B1, 'LConn', 1);
J1 = blk('sm_lib/Joints/Revolute Joint', 'J1 (M1)', [300 y 350 y + 50]);
bJ1 = port(J1, 'LConn', 1);
set_param(J1, 'MotionActuationMode', 'InputMotion', 'TorqueActuationMode', 'ComputedTorque');
add_line(m, port(B1, 'RConn', 1), bJ1, 'autorouting', 'on');
y = y + 70;
parts(J1, F1c, link1, 420);
% motor M2 jen jako bodová hmotnost (bez geometrie) v těžišti jeho těla
RTm = rigidT('RT motor M2 (mass)', 420, F1c \ Tr([P2(1:2); z_mot2]));
MI = blk('sm_lib/Body Elements/Inertia', 'motor M2 (mass only)', [520 y 570 y + 40], ...
    'InertiaType', 'PointMass', 'Mass', 'm_mot');
try, set_param(MI, 'GraphicType', 'None'); catch, end   % bez značky v Mechanics Explorer
c(J1, 'RConn', 1, RTm, 'LConn', 1); c(RTm, 'RConn', 1, MI, 'RConn', 1);
y = y + 70;

% ---- kloub 2 + rameno 2 + hrot ----
y = y + 40;
B2 = rigidT('J2 axis', 420, F1c \ (Tr(P2) * Rz(q1c)));
c(J1, 'RConn', 1, B2, 'LConn', 1);
J2 = blk('sm_lib/Joints/Revolute Joint', 'J2 (M2)', [560 y 610 y + 50]);
bJ2 = port(J2, 'LConn', 1);
set_param(J2, 'MotionActuationMode', 'InputMotion', 'TorqueActuationMode', 'ComputedTorque');
add_line(m, port(B2, 'RConn', 1), bJ2, 'autorouting', 'on');
y = y + 70;
parts(J2, F2c, link2, 680);
RTt = rigidT('pen tip', 680, F2c \ Tr(tip));
TIP = blk('sm_lib/Body Elements/Spherical Solid', 'Tip', [780 y 830 y + 40], ...
    'SphereRadius', '0.002', 'GraphicDiffuseColor', '[0.9 0.1 0.1]');
c(J2, 'RConn', 1, RTt, 'LConn', 1); c(RTt, 'RConn', 1, TIP, 'RConn', 1);

% ---- snímač hrotu vůči ose kloubu 1 (jako scara_fk) ----
y = y + 80;
RB = rigidT('robot base (J1 axis, pen plane)', 160, Tr([P1(1:2); tip(3)]));
c(W, 'RConn', 1, RB, 'LConn', 1);
TS = blk('sm_lib/Frames and Transforms/Transform Sensor', 'Tip position', [780 y 840 y + 50]);
oldR = get_param(TS, 'PortHandles'); oldR = oldR.RConn;
set_param(TS, 'MeasurementFrame', 'Base', 'SenseX', 'on', 'SenseY', 'on');
c(RB, 'RConn', 1, TS, 'LConn', 1);
pTS = get_param(TS, 'PortHandles');
add_line(m, port(RTt, 'RConn', 1), pTS.RConn(1), 'autorouting', 'on');
newR = setdiff(pTS.RConn, oldR, 'stable');

% ---- zdroj úhlů: záznam (In1 + mb_in) nebo živě z běžící desky (MB_LIVE = 1) ----
% živě: Interpreted MATLAB Function volá zrcadlo_cteni.m každých 50 ms
yl = y + 260;
blk('simulink/Sources/Clock', 'Clock', [40 yl 70 yl + 30]);
blk('simulink/User-Defined Functions/Interpreted MATLAB Function', 'live angles', [110 yl 230 yl + 30], ...
    'MATLABFcn', 'zrcadlo_cteni(u)', 'OutputDimensions', '2', 'SampleTime', '0.05');
blk('simulink/Signal Routing/Demux', 'Demux live', [260 yl - 5 265 yl + 35], 'Outputs', '2');
add_line(m, 'Clock/1', 'live angles/1');
add_line(m, 'live angles/1', 'Demux live/1');
blk('simulink/Sources/Constant', 'MB_LIVE', [180 yl + 60 230 yl + 80], 'Value', 'MB_LIVE');

% ---- vstupy th1, th2 [°] -> q = dir*th + off -> klouby ----
inp = {'th1', 'kin_dir_1', 'kin_off_1', J1, bJ1; 'th2', 'kin_dir_2', 'kin_off_2', J2, bJ2};
for k = 1:2
    y0 = y + 100 + 80 * (k - 1);
    blk('simulink/Sources/In1', inp{k, 1}, [40 y0 70 y0 + 14]);
    vs = ['source ' inp{k, 1}];                       % MB_LIVE >= 0.5 -> živě, jinak záznam
    blk('simulink/Signal Routing/Switch', vs, [300 y0 - 15 330 y0 + 35], ...
        'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');
    blk('simulink/Math Operations/Gain', ['dir ' inp{k, 1}], [370 y0 - 3 410 y0 + 17], 'Gain', inp{k, 2});
    blk('simulink/Math Operations/Bias', ['off ' inp{k, 1}], [440 y0 - 3 480 y0 + 17], 'Bias', inp{k, 3});
    sp = blk('nesl_utility/Simulink-PS Converter', ['q' num2str(k) ' [deg]'], [520 y0 - 5 560 y0 + 19], ...
        'Unit', 'deg', 'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', ...
        'InputFilterTimeConstant', 'mb_tc');
    add_line(m, sprintf('Demux live/%d', k), [vs '/1'], 'autorouting', 'on');
    add_line(m, 'MB_LIVE/1', [vs '/2'], 'autorouting', 'on');
    add_line(m, [inp{k, 1} '/1'], [vs '/3'], 'autorouting', 'on');
    add_line(m, [vs '/1'], ['dir ' inp{k, 1} '/1']);
    add_line(m, ['dir ' inp{k, 1} '/1'], ['off ' inp{k, 1} '/1']);
    add_line(m, ['off ' inp{k, 1} '/1'], ['q' num2str(k) ' [deg]/1']);
    pj = get_param(inp{k, 4}, 'PortHandles');
    add_line(m, port(sp, 'RConn', 1), setdiff(pj.LConn, inp{k, 5}), 'autorouting', 'on');
end
outn = {'tip_x', 'tip_y'};
for k = 1:2
    y0 = y + 60 * (k - 1);
    cv = blk('nesl_utility/PS-Simulink Converter', ['PS-S ' outn{k}], [900 y0 940 y0 + 24], 'Unit', 'm');
    blk('simulink/Sinks/Out1', outn{k}, [980 y0 + 5 1010 y0 + 19]);
    add_line(m, newR(k), port(cv, 'LConn', 1), 'autorouting', 'on');
    add_line(m, ['PS-S ' outn{k} '/1'], [outn{k} '/1']);
    set_param(port(cv, 'Outport', 1), 'DataLogging', 'on', 'DataLoggingName', outn{k}, ...
        'DataLoggingNameMode', 'Custom');
end

a = Simulink.Annotation(m, sprintf(['SCARA – 3D model z dílů CAD (vygenerováno make_scara_mb_cad.m z cad/parts).\n' ...
    'CAD: L1 = %.2f mm, L2 = %.2f mm. Vstupy th1, th2 = úhly motorů [°]; q = kin_dir*th + kin_off, q = 0 -> rameno podél +x.\n' ...
    'Zdroj úhlů: MB_LIVE = 0 -> mb_in = [t th1 th2] (prehraj_beh.m), MB_LIVE = 1 -> živě z běžící desky (zrcadlo_live.m).'], L1c, L2c));
a.Position = [40 -90 900 -30];

set_param(m, 'PreLoadFcn', sprintf(['if ~exist(''scara_kin'', ''var''), run(''constants.m''); end\n' ...
    'if ~exist(''mb_in'', ''var'')   %% ukázka: kloub 1 +-90 deg, kloub 2 jedna otáčka\n' ...
    '    t_ = (0:0.01:8)''; mb_in = [t_, 90*sin(2*pi*t_/8), 360*t_/8]; clear t_\n' ...
    'end\n' ...
    'if ~exist(''MB_LIVE'', ''var''), MB_LIVE = 0; end\n' ...
    'if ~exist(''mb_tc'', ''var''), mb_tc = 0.005; end']), ...
    'InitFcn', 'if ~exist(''scara_kin'', ''var''), run(''constants.m''); end', ...
    'LoadExternalInput', 'on', 'ExternalInput', 'mb_in', 'StopTime', 'mb_in(end,1)', ...
    'SolverType', 'Variable-step', 'Solver', 'ode23t', 'MaxStep', '0.01', ...
    'SignalLogging', 'on', 'SignalLoggingName', 'logsout', 'SimMechanicsOpenEditorOnUpdate', 'on');
set_param(m, 'Description', 'SCARA 3D model z dílů CAD (Simscape Multibody); vstupy th1, th2 [deg].');
save_system(m, mf);
fprintf('saved %s\n', which([m '.slx']));
end
