function make_scara_mb
%MAKE_SCARA_MB  Postaví scara_mb.slx: 3D model SCARA v Simscape Multibody z jednoduchých tvarů.
%
%   make_scara_mb      % přepíše scara_mb.slx (záloha předchozí verze: scara_mb_zaloha.slx)
%
%   Model je čistě kinematický: klouby se pohybují podle vstupů th1, th2 [°] (úhly
%   motorů M1, M2 jako signály theta, theta_2), převod na úhel kloubu podle
%   kin_dir_* a kin_off_* z constants.m. Výstupy tip_x, tip_y [m] = poloha špičky
%   (Transform Sensor). Vstupní data: proměnná mb_in = [t th1 th2] v pracovním
%   prostoru (External Input); bez ní PreLoadFcn vytvoří ukázkový pohyb.
%
%   Rozměry: sekce 1 a 1d v constants.m (L1, L2, w_arm, h_arm, d_mot, l_mot, base_*).
%   Po exportu z Inventoru se tvary (Brick/Cylinder Solid) nahradí File Solid bloky.
% -------------------------------------------------------------------------
proj = fileparts(fileparts(mfilename('fullpath')));   % kořen projektu (skript je v podsložce)
mdir = fullfile(proj, 'archiv');                          % sem se ukládá model
cd(proj);
m = 'scara_mb';
evalin('base', 'run(''constants.m'')');
if bdIsLoaded(m), close_system(m, 0); end
mf = fullfile(mdir, [m '.slx']);
if isfile(mf), copyfile(mf, fullfile(mdir, [m '_zaloha.slx'])); delete(mf); end
new_system(m);

% ---- pomocné funkce pro bloky ----
pos = @(x, y, w, h) [x y x+w y+h];
    function h = blk(lib, name, p, varargin)
        h = add_block(lib, [m '/' name], 'Position', p, varargin{:});
    end
    function c(h1, side1, i1, h2, side2, i2)   % spojení fyzických portů (connect)
        p1 = get_param(h1, 'PortHandles'); p2 = get_param(h2, 'PortHandles');
        add_line(m, p1.(side1)(i1), p2.(side2)(i2), 'autorouting', 'on');
    end
    function h = port(b, side, i)               % handle portu bloku (port handle)
        ph = get_param(b, 'PortHandles'); h = ph.(side)(i);
    end
    function rt = rigid(name, p, xyz)           % Rigid Transform s posunem xyz [m]
        rt = blk('sm_lib/Frames and Transforms/Rigid Transform', name, p, ...
            'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', xyz);
    end

% ---- svět, konfigurace ----
W  = blk('sm_lib/Frames and Transforms/World Frame', 'World', pos(40, 200, 40, 40));
MC = blk('sm_lib/Utilities/Mechanism Configuration', 'Mechanism Configuration', pos(40, 300, 40, 40));
SC = blk('nesl_utility/Solver Configuration', 'Solver Configuration', pos(40, 380, 40, 40));
c(W, 'RConn', 1, MC, 'RConn', 1);
c(W, 'RConn', 1, SC, 'RConn', 1);

% ---- základna (base) ----
RTb = rigid('base center', pos(140, 100, 50, 40), '[0 0 base_h/2]');
B0  = blk('sm_lib/Body Elements/Brick Solid', 'Base', pos(240, 100, 50, 40), ...
    'BrickDimensions', '[base_xy base_xy base_h]', 'GraphicDiffuseColor', '[0.35 0.35 0.4]');
c(W, 'RConn', 1, RTb, 'LConn', 1); c(RTb, 'RConn', 1, B0, 'RConn', 1);

% ---- kloub 1 (joint 1) ----
RTj1 = rigid('J1 axis (top of base)', pos(140, 200, 50, 40), '[0 0 base_h]');
J1 = blk('sm_lib/Joints/Revolute Joint', 'J1 (M1)', pos(300, 200, 50, 50));
pJ1 = get_param(J1, 'PortHandles'); bJ1 = pJ1.LConn(1);   % B port před přidáním vstupu q
set_param(J1, 'MotionActuationMode', 'InputMotion', 'TorqueActuationMode', 'ComputedTorque', ...
    'SensePosition', 'on');
c(W, 'RConn', 1, RTj1, 'LConn', 1);
add_line(m, port(RTj1, 'RConn', 1), bJ1, 'autorouting', 'on');

% ---- rameno 1 (link 1) + motor M2 na jeho konci ----
RTl1 = rigid('link 1 center', pos(420, 120, 50, 40), '[L1/2 0 h_arm/2]');
A1 = blk('sm_lib/Body Elements/Brick Solid', 'Arm 1', pos(520, 120, 50, 40), ...
    'BrickDimensions', '[L1+w_arm w_arm h_arm]', 'Density', 'rho_ABS*infill', ...
    'GraphicDiffuseColor', '[0.2 0.45 0.85]');
RTm = rigid('motor M2 center', pos(420, 200, 50, 40), '[L1 0 -l_mot/2]');
MOT = blk('sm_lib/Body Elements/Cylindrical Solid', 'Motor M2', pos(520, 200, 50, 40), ...
    'CylinderRadius', 'd_mot/2', 'CylinderLength', 'l_mot', 'BasedOnType', 'Mass', 'Mass', 'm_mot', ...
    'GraphicDiffuseColor', '[0.75 0.75 0.75]');
RTj2 = rigid('J2 axis (top of arm 1)', pos(420, 280, 50, 40), '[L1 0 h_arm]');
c(J1, 'RConn', 1, RTl1, 'LConn', 1); c(RTl1, 'RConn', 1, A1, 'RConn', 1);
c(J1, 'RConn', 1, RTm, 'LConn', 1);  c(RTm, 'RConn', 1, MOT, 'RConn', 1);
c(J1, 'RConn', 1, RTj2, 'LConn', 1);

% ---- kloub 2 (joint 2) ----
J2 = blk('sm_lib/Joints/Revolute Joint', 'J2 (M2)', pos(560, 280, 50, 50));
pJ2 = get_param(J2, 'PortHandles'); bJ2 = pJ2.LConn(1);
set_param(J2, 'MotionActuationMode', 'InputMotion', 'TorqueActuationMode', 'ComputedTorque', ...
    'SensePosition', 'on');
add_line(m, port(RTj2, 'RConn', 1), bJ2, 'autorouting', 'on');

% ---- rameno 2 (link 2) + špička (tip) ----
RTl2 = rigid('link 2 center', pos(680, 200, 50, 40), '[L2/2 0 h_arm/2]');
A2 = blk('sm_lib/Body Elements/Brick Solid', 'Arm 2', pos(780, 200, 50, 40), ...
    'BrickDimensions', '[L2+w_arm w_arm h_arm]', 'Density', 'rho_ABS*infill', ...
    'GraphicDiffuseColor', '[0.95 0.55 0.15]');
RTt = rigid('tip', pos(680, 300, 50, 40), '[L2 0 0]');
TIP = blk('sm_lib/Body Elements/Spherical Solid', 'Tip', pos(780, 300, 50, 40), ...
    'SphereRadius', '0.006', 'GraphicDiffuseColor', '[0.9 0.1 0.1]');
c(J2, 'RConn', 1, RTl2, 'LConn', 1); c(RTl2, 'RConn', 1, A2, 'RConn', 1);
c(J2, 'RConn', 1, RTt, 'LConn', 1);  c(RTt, 'RConn', 1, TIP, 'RConn', 1);

% ---- snímač polohy špičky (Transform Sensor: World -> tip) ----
TS = blk('sm_lib/Frames and Transforms/Transform Sensor', 'Tip position', pos(780, 420, 60, 50));
pTS = get_param(TS, 'PortHandles'); oldR = pTS.RConn;
set_param(TS, 'MeasurementFrame', 'World', 'SenseX', 'on', 'SenseY', 'on');
c(W, 'RConn', 1, TS, 'LConn', 1);
pTS = get_param(TS, 'PortHandles');
fRT = pTS.RConn(1);                                   % F port (zůstal)
newR = setdiff(pTS.RConn, oldR, 'stable');           % nové porty x, y
assert(numel(newR) == 2, 'Transform Sensor: expected 2 new ports');
add_line(m, port(RTt, 'RConn', 1), fRT, 'autorouting', 'on');

% ---- vstupy th1, th2 [°] -> q = dir*th + off -> Simulink-PS -> klouby ----
inp = {'th1', 'kin_dir_1', 'kin_off_1', J1, bJ1, 160; 'th2', 'kin_dir_2', 'kin_off_2', J2, bJ2, 520};
for k = 1:2
    y0 = 560 + 80 * (k - 1);
    ip = blk('simulink/Sources/In1', inp{k, 1}, pos(40, y0, 30, 14));
    g  = blk('simulink/Math Operations/Gain', ['dir ' inp{k, 1}], pos(110, y0 - 3, 40, 20), 'Gain', inp{k, 2});
    bi = blk('simulink/Math Operations/Bias', ['off ' inp{k, 1}], pos(180, y0 - 3, 40, 20), 'Bias', inp{k, 3});
    sp = blk('nesl_utility/Simulink-PS Converter', ['q' num2str(k) ' [deg]'], pos(260, y0 - 5, 40, 24), ...
        'Unit', 'deg', 'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', ...
        'InputFilterTimeConstant', '0.005');
    add_line(m, [inp{k, 1} '/1'], ['dir ' inp{k, 1} '/1']);
    add_line(m, ['dir ' inp{k, 1} '/1'], ['off ' inp{k, 1} '/1']);
    add_line(m, ['off ' inp{k, 1} '/1'], ['q' num2str(k) ' [deg]/1']);
    pj = get_param(inp{k, 4}, 'PortHandles');
    qport = setdiff(pj.LConn, inp{k, 5});             % nový vstupní port q kloubu
    psp = get_param(sp, 'PortHandles');
    add_line(m, psp.RConn(1), qport(1), 'autorouting', 'on');
end

% ---- výstupy tip_x, tip_y [m] ----
outn = {'tip_x', 'tip_y'};
for k = 1:2
    y0 = 420 + 60 * (k - 1);
    cv = blk('nesl_utility/PS-Simulink Converter', ['PS-S ' outn{k}], pos(900, y0, 40, 24), 'Unit', 'm');
    op = blk('simulink/Sinks/Out1', outn{k}, pos(980, y0 + 5, 30, 14));
    pcv = get_param(cv, 'PortHandles');
    add_line(m, newR(k), pcv.LConn(1), 'autorouting', 'on');
    add_line(m, ['PS-S ' outn{k} '/1'], [outn{k} '/1']);
    set_param(port(cv, 'Outport', 1), 'DataLogging', 'on', 'DataLoggingName', outn{k}, ...
        'DataLoggingNameMode', 'Custom');
end

% ---- poznámka ----
a = Simulink.Annotation(m, sprintf(['SCARA – 3D model z jednoduchých tvarů (vygenerováno make_scara_mb.m).\n' ...
    'Vstupy th1, th2 = úhly motorů M1, M2 [°] (theta, theta_2); q = kin_dir*th + kin_off.\n' ...
    'Data: mb_in = [t th1 th2] (External Input), např. z prehraj_beh.m. Rozměry: constants.m, sekce 1 a 1d.']));
a.Position = [40 -80 760 -30];

% ---- nastavení modelu ----
set_param(m, 'PreLoadFcn', sprintf(['if ~exist(''scara_kin'', ''var''), run(''constants.m''); end\n' ...
    'if ~exist(''mb_in'', ''var'')   %% ukázka: kloub 1 +-90 deg, kloub 2 jedna otáčka\n' ...
    '    t_ = (0:0.01:8)''; mb_in = [t_, 90*sin(2*pi*t_/8), 360*t_/8]; clear t_\n' ...
    'end']), ...
    'InitFcn', 'if ~exist(''scara_kin'', ''var''), run(''constants.m''); end', ...
    'LoadExternalInput', 'on', 'ExternalInput', 'mb_in', ...
    'StopTime', 'mb_in(end,1)', 'SolverType', 'Variable-step', 'Solver', 'ode23t', ...
    'MaxStep', '0.01', 'SignalLogging', 'on', 'SignalLoggingName', 'logsout', ...
    'SimMechanicsOpenEditorOnUpdate', 'on');
set_param(m, 'Description', 'SCARA 3D model (Simscape Multibody), jednoduché tvary; vstupy th1, th2 [deg].');
save_system(m, mf);
fprintf('saved %s\n', which([m '.slx']));
end
