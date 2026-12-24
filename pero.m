function pero(stav, varargin)
%PERO  Zvedne nebo spustí fixu (servo SG90) na uložené polohy servo_up_us / servo_down_us.
%
%   pero('nahoru')   nebo pero(1)    % fixa nahoře (PEN = 1)
%   pero('dolu')     nebo pero(0)    % fixa dole   (PEN = 0)
%   pero(..., 'Model', 'scara_hw_2m_test')   % jiný model (výchozí scara_hw_2m)
%
%   Přepne servo z ručního režimu (servo_test) na polohy z constants.m (SERVO_MAN = 0)
%   a pošle změnu na desku (model musí běžet v External mode).
% -------------------------------------------------------------------------
nastav_cesty;                                  % podsložky projektu do cesty, aktuální složka = kořen
o = struct('Model', 'scara_hw_2m');
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
if ischar(stav) || isstring(stav)
    switch lower(char(stav))
        case {'nahoru', 'up', 'nahore'}, p = 1;
        case {'dolu', 'down', 'dole'},   p = 0;
        otherwise, error('pero: use ''nahoru'' or ''dolu''');
    end
else
    p = double(stav ~= 0);
end
if ~evalin('base', 'exist(''servo_up_us'', ''var'')'), evalin('base', 'run(''constants.m'')'); end
assignin('base', 'PEN', p);
assignin('base', 'SERVO_MAN', 0);
m = o.Model;
if bdIsLoaded(m) && any(strcmp(get_param(m, 'SimulationStatus'), {'external', 'running'}))
    set_param(m, 'SimulationCommand', 'update');
end
names = {'dole', 'nahoře'}; us = evalin('base', sprintf('servo_%s_us', ifelse(p, 'up', 'down')));
fprintf('fixa %s (%d µs)\n', names{p + 1}, us);
end

function v = ifelse(c, a, b)
if c, v = a; else, v = b; end
end
