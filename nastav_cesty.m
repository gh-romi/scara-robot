function koren = nastav_cesty
%NASTAV_CESTY  Přidá podsložky projektu do cesty MATLABu a přepne do kořene projektu.
%
%   nastav_cesty         % jednou po spuštění MATLABu (příkazy v kořeni ho volají samy)
%   koren = nastav_cesty % vrátí cestu ke kořeni projektu
%
%   Kořen musí být aktuální složka: model scara_hw_2m při otevření načítá
%   constants.m z aktuální složky a 3D model hledá díly v cad/parts.
%   Složka archiv/ se do cesty nepřidává (staré modely, nepoužívají se).
koren = fileparts(mfilename('fullpath'));
addpath(fullfile(koren, 'funkce'), fullfile(koren, 'mereni'), ...
    fullfile(koren, 'vizualizace'), fullfile(koren, 'simulace'));
cd(koren);
end
