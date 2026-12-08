function r = posledni_beh(model)
%POSLEDNI_BEH  Nejnovější běh (run) daného modelu v Data Inspectoru se signálem theta.
%
%   r = posledni_beh('scara_hw_2m')   % [] když takový běh není
%
%   Simulink.sdi.Run.getLatest nestačí: když současně běží 3D zrcadlo (scara_mb_cad),
%   je nejnovější běh jeho simulace, ne deska. Název běhu má tvar 'Run N: <model>'.
r = [];
ids = Simulink.sdi.getAllRunIDs;
for i = numel(ids):-1:1
    c = Simulink.sdi.getRun(ids(i));
    if endsWith(c.Name, [': ' model]) && ~isempty(c.getSignalsByName('theta'))
        r = c;
        return
    end
end
end
