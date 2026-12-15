function H = hmotnosti_cad(f, rho)
%HMOTNOSTI_CAD  Odhad hmotností tištěných dílů a momentů setrvačnosti kloubů z CAD (zpráva, A8).
%
%   H = hmotnosti_cad            % PETG 1270 kg/m^3, efektivní zaplnění f = 0,5
%   H = hmotnosti_cad(0.6)       % jiné efektivní zaplnění (40% výplň + plné stěny)
%   H = hmotnosti_cad(f, rho)
%
%   Objem, těžiště a moment setrvačnosti každého dílu spočítá Simscape Multibody
%   (File Solid, 'CalculateFromGeometry') z cad/parts/*.step; polohy dílů v sestavě
%   jsou v cad/parts/parts.csv. Model se staví jen v paměti a neukládá se.
%   Motor M2 (0,10 kg, odhad z constants.m), servo (9 g) a fixa (10 g) jsou hmotné body.
%   Stojan a konzole jsou z původního CAD exportu (později upravené).
if nargin < 1, f = 0.5; end
if nargin < 2, rho = 1270; end
proj = fileparts(fileparts(mfilename('fullpath')));
pdir = fullfile(proj, 'cad', 'parts');
parts = {'stojan_1', 'rameno0_1', 'deska_1', 'naboj_1', 'rameno1_1', 'deska_2', ...
    'naboj_2', 'rameno2_1', 'krouzek_1'};
m_mot = 0.10; m_srv = 0.009; m_fix = 0.010;           % [kg] hmotné body

% ---- hmotnostní vlastnosti dílů (hustota 1000 kg/m^3 -> m [kg] = V [dm^3]) ----
m = 'tmp_hmotnosti_cad';
if bdIsLoaded(m), close_system(m, 0); end
new_system(m); load_system('sm_lib'); load_system('nesl_utility'); load_system('simulink');
cl = onCleanup(@() close_system(m, 0));
ph = @(b) get_param(b, 'PortHandles');
W  = add_block('sm_lib/Frames and Transforms/World Frame', [m '/W']);
MC = add_block('sm_lib/Utilities/Mechanism Configuration', [m '/MC'], 'GravityVector', '[0 0 0]');
SC = add_block('nesl_utility/Solver Configuration', [m '/SC']);
add_line(m, ph(W).RConn(1), ph(MC).RConn(1)); add_line(m, ph(W).RConn(1), ph(SC).RConn(1));
units = {'kg', 'm', 'kg*m^2'}; k = 0;
for i = 1:numel(parts)
    J = add_block('sm_lib/Joints/6-DOF Joint', sprintf('%s/J%d', m, i));
    F = add_block('sm_lib/Body Elements/File Solid', sprintf('%s/F%d', m, i), ...
        'ExtGeomFileName', fullfile(pdir, [parts{i} '.step']), 'ExtGeomFileUnits', 'mm', ...
        'InertiaType', 'CalculateFromGeometry', 'BasedOnType', 'Density', 'Density', '1000');
    S = add_block('sm_lib/Body Elements/Inertia Sensor', sprintf('%s/S%d', m, i), ...
        'SenseMass', 'on', 'SenseCenterOfMass', 'on', 'SenseCenteredInertiaMatrix', 'on', ...
        'MeasurementFrame', 'Attached');
    add_line(m, ph(W).RConn(1), ph(J).LConn(1));
    add_line(m, ph(J).RConn(1), ph(F).RConn(1));
    add_line(m, ph(F).RConn(1), ph(S).LConn(1));
    p = ph(S);
    for j = 1:3
        k = k + 1;
        Cv = add_block('nesl_utility/PS-Simulink Converter', sprintf('%s/C%d', m, k), 'Unit', units{j});
        O = add_block('simulink/Sinks/Out1', sprintf('%s/O%d', m, k));
        add_line(m, p.RConn(j), ph(Cv).LConn(1));
        add_line(m, ph(Cv).Outport(1), ph(O).Inport(1));
    end
end
set_param(m, 'StopTime', '1e-3', 'SaveOutput', 'on', 'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on');
yo = sim(m).yout;

% ---- poloha dílů v sestavě ----
C = readtable(fullfile(pdir, 'parts.csv'), 'TextType', 'char');
T = containers.Map;
for i = 1:height(C), r = C{i, 3:14}; T(C.instance{i}) = [reshape(r, 4, 3)'; 0 0 0 1]; end
pos = @(nm) T(nm) * [0; 0; 0; 1] / 1000;               % [m] počátek dílu
P1 = pos('naboj_1'); P1 = P1(1:2);                      % osa kloubu 1
P2 = pos('naboj_2'); P2 = P2(1:2);                      % osa kloubu 2

s = rho * f / 1000;                                      % přepočet z hustoty 1000
H.dily = table('Size', [numel(parts) 2], 'VariableTypes', {'string', 'double'}, ...
    'VariableNames', {'dil', 'm_g'});
B = struct();
for i = 1:numel(parts)
    Ti = T(parts{i}); R = Ti(1:3, 1:3); t = Ti(1:3, 4) / 1000;
    c = squeeze(yo{3*i - 1}.Values.Data); c = c(:, end);
    I = yo{3*i}.Values.Data; I = I(:, :, end);
    b.m = yo{3*i - 2}.Values.Data(end) * s;
    b.c = R * c + t; b.c = b.c(1:2);
    b.Izz = R(3, :) * I * R(3, :)' * s;                  % kolem svislé osy těžištěm
    B.(parts{i}) = b;
    H.dily(i, :) = {parts{i}, b.m * 1000};
end
H.celkem_g = sum(H.dily.m_g);

% ---- skupina ramene 1 (kolem osy 1) a ramene 2 ----
J1r1 = m_mot * sum((P2 - P1).^2);                        % motor M2 v ose kloubu 2
for nm = {'naboj_1', 'rameno1_1', 'deska_2'}
    b = B.(nm{1}); J1r1 = J1r1 + b.Izz + b.m * sum((b.c - P1).^2);
end
it = {};                                                 % {m, poloha, Izz} ramene 2
for nm = {'naboj_2', 'rameno2_1', 'krouzek_1'}
    b = B.(nm{1}); it(end + 1, :) = {b.m, b.c, b.Izz}; %#ok<AGROW>
end
ps = pos('SG90SG90_Micro_Servo_9g_Tower_Pro_1_1'); pf = pos('Fixa_1');
it(end + 1, :) = {m_srv, ps(1:2), 0}; it(end + 1, :) = {m_fix, pf(1:2), 0};
m2 = sum([it{:, 1}]);
c2 = zeros(2, 1); for i = 1:size(it, 1), c2 = c2 + it{i, 1} * it{i, 2}; end; c2 = c2 / m2;
J2T = 0; for i = 1:size(it, 1), J2T = J2T + it{i, 3} + it{i, 1} * sum((it{i, 2} - c2).^2); end
l1 = norm(P2 - P1); c2d = norm(c2 - P2);

H.m2_g = m2 * 1000;                                     % rameno 2 se vším, co nese
H.c2_mm = c2d * 1000;                                   % těžiště ramene 2 od osy 2
H.J1_rameno1 = J1r1;                                    % [kg m^2] rameno 1 + motor M2 kolem osy 1
H.J2 = J2T + m2 * c2d^2;                                % [kg m^2] kolem osy 2
H.J1_slozene = J1r1 + J2T + m2 * (l1 - c2d)^2;          % [kg m^2] theta2 = ±180°
H.J1_natazene = J1r1 + J2T + m2 * (l1 + c2d)^2;         % [kg m^2] theta2 = 0
fprintf('PETG %.0f kg/m^3, efektivni zaplneni %.2f\n', rho, f);
disp(H.dily);
fprintf('celkem tistene dily: %.0f g\n', H.celkem_g);
fprintf('rameno 2 se servem a fixou: %.0f g, teziste %.1f mm od osy 2\n', H.m2_g, H.c2_mm);
fprintf('J1 = %.2e (slozene) az %.2e (natazene) kg m^2, J2 = %.2e kg m^2\n', ...
    H.J1_slozene, H.J1_natazene, H.J2);
end
