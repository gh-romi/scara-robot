function th = zrcadlo_cteni(~)
%ZRCADLO_CTENI  Poslední naměřené úhly [theta; theta_2] z běžícího běhu desky (Data Inspector).
%
%   Volá ji blok „live angles“ (Interpreted MATLAB Function) v scara_mb_cad.slx při
%   živém zrcadlení (MB_LIVE = 1). Hledá nejnovější běh, jehož název obsahuje text
%   mb_live_src (výchozí 'scara_hw_2m') a který má signály theta, theta_2; běh
%   kontroluje znovu každou sekundu (nový Connect + Run na desce = nový běh).
%   Když data nejsou, drží poslední hodnotu. Stav se nuluje příkazem
%   clear zrcadlo_cteni (dělá zrcadlo_live při startu).

persistent rid last t_chk src
if ~evalin('base', 'exist(''MB_LIVE'', ''var'') && MB_LIVE >= 0.5')   % přehrávání: nic nečíst
    th = [0; 0]; return
end
if isempty(last)
    last = [0; 0]; rid = []; t_chk = [];
    src = 'scara_hw_2m';
    if evalin('base', 'exist(''mb_live_src'', ''var'')'), src = evalin('base', 'mb_live_src'); end
end
try
    if isempty(rid) || isempty(t_chk) || toc(t_chk) > 1      % najít / obnovit běh (run)
        t_chk = tic;
        ids = Simulink.sdi.getAllRunIDs;
        for i = numel(ids):-1:1
            r = Simulink.sdi.getRun(ids(i));
            if contains(r.Name, src) && ~isempty(r.getSignalsByName('theta'))
                rid = ids(i); break
            end
        end
    end
    if ~isempty(rid)
        r = Simulink.sdi.getRun(rid);
        nm = {'theta', 'theta_2'};
        for k = 1:2
            s = r.getSignalsByName(nm{k});
            if ~isempty(s)
                d = s(1).Values.Data;
                if ~isempty(d), last(k) = double(d(end)); end
            end
        end
    end
catch
end
th = last;
end
