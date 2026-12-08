function us = servo_test(us, varargin)
%SERVO_TEST  Ruční nastavení serva SG90 (zvedání fixy) – hledání poloh „nahoře“ a „dole“.
%
%   servo_test(1600)        % impuls 1600 µs (ruční režim SERVO_MAN = 1), hned na desku
%   servo_test              % okno: tlačítka -50/-10/+10/+50 µs, klávesy šipky (←/→ = ±10,
%                           % ↑/↓ = ±50), „ulož NAHOŘE“ / „ulož DOLE“ -> servo_up_us /
%                           % servo_down_us v pracovním prostoru + řádek pro constants.m
%   servo_test(..., 'Model', 'scara_hw_2m_test')   % jiný model (výchozí scara_hw_2m)
%
%   Předpoklad: model běží v External mode (Connect + Run). Impuls je na desce omezen
%   na servo_min_us .. servo_max_us (constants.m). Postup hledání:
%     1) od 1500 µs po krocích k papíru, až se fixa právě dotkne -> ještě ~50 µs dál
%        (fixa lehce tlačí), ulož DOLE; servo nesmí bzučet (tlačí moc),
%     2) opačným směrem, až je hrot ~3–5 mm nad papírem -> ulož NAHOŘE,
%     3) vypsané řádky zapiš do constants.m (sekce 6), přepínání pak: pero('nahoru'/'dolu').
% -------------------------------------------------------------------------
o = struct('Model', 'scara_hw_2m');
if nargin >= 1 && ischar(us), varargin = [{us} varargin]; us = []; end
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
if ~evalin('base', 'exist(''servo_us'', ''var'')'), evalin('base', 'run(''constants.m'')'); end
if nargin >= 1 && ~isempty(us)
    us = send(us, o.Model);
    return
end

% ---- okno ----
us = evalin('base', 'servo_us');
f = figure('Name', 'servo_test – SG90', 'NumberTitle', 'off', 'MenuBar', 'none', ...
    'ToolBar', 'none', 'Position', [200 200 460 260], 'Color', 'w', 'KeyPressFcn', @key);
val = uicontrol(f, 'Style', 'text', 'Position', [20 185 420 50], 'FontSize', 26, ...
    'BackgroundColor', 'w', 'String', '');
info = uicontrol(f, 'Style', 'text', 'Position', [20 150 420 30], 'FontSize', 10, ...
    'BackgroundColor', 'w', 'String', '');
steps = [-50 -10 10 50];
for k = 1:4
    uicontrol(f, 'Style', 'pushbutton', 'String', sprintf('%+d µs', steps(k)), ...
        'Position', [20 + 105 * (k - 1) 95 95 40], 'FontSize', 12, 'Callback', @(~, ~) step(steps(k)));
end
uicontrol(f, 'Style', 'pushbutton', 'String', 'ulož NAHOŘE', 'Position', [20 30 200 45], ...
    'FontSize', 12, 'Callback', @(~, ~) save_pos('servo_up_us', 'nahoře'));
uicontrol(f, 'Style', 'pushbutton', 'String', 'ulož DOLE', 'Position', [240 30 200 45], ...
    'FontSize', 12, 'Callback', @(~, ~) save_pos('servo_down_us', 'dole'));
show();
us = send(us, o.Model);

    function step(d)
        us = send(us + d, o.Model);
        show();
    end
    function key(~, e)
        switch e.Key
            case 'leftarrow', step(-10);
            case 'rightarrow', step(10);
            case 'downarrow', step(-50);
            case 'uparrow', step(50);
        end
    end
    function save_pos(var, txt)
        assignin('base', var, us);
        fprintf('%-14s = %4d;      %% [µs] Poloha „fixa %s“ (změřeno servo_test)\n', var, us, txt);
        show();
    end
    function show()
        if ~isvalid(f), return; end
        val.String = sprintf('%d µs', us);
        info.String = sprintf('uloženo: nahoře %d µs, dole %d µs   (šipky ←→ ±10, ↑↓ ±50)', ...
            evalin('base', 'servo_up_us'), evalin('base', 'servo_down_us'));
    end
end

function us = send(us, m)
% omezit, nastavit ruční režim a poslat na desku (update), pokud model běží
us = round(min(max(us, evalin('base', 'servo_min_us')), evalin('base', 'servo_max_us')));
assignin('base', 'servo_us', us);
assignin('base', 'SERVO_MAN', 1);
if bdIsLoaded(m) && any(strcmp(get_param(m, 'SimulationStatus'), {'external', 'running'}))
    set_param(m, 'SimulationCommand', 'update');
    fprintf('servo: %d µs\n', us);
else
    fprintf('servo: %d µs set in the workspace only (%s is not running in External mode)\n', us, m);
end
end
