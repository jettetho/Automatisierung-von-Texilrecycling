% Führt Forward- und Backward-Profil zusammen
% und erzeugt eine zeitbasierte Gelenktrajektorie.
%
% INPUT:
%   path       Struktur aus parameterizePath()
%   forward    Forward-Profil
%   backward   Backward-Profil
%
% OUTPUT:
%   qt         Gelenkposition
%   qdt        Gelenkgeschwindigkeit
%   qddt       Gelenkbeschleunigung
%   tt         Zeitachse
%   sdFinal   finales Geschwindigkeitsprofil

function [qt, qdt, qddt, tt, sdFinal] = mergeProfiles(path, forward, backward)

    % Geschwindigkeitsprofil aus Forward und Backward
    sdFinal = min(forward.sd, backward.sd);

    s = path.s;

    % Zeit aus ds/dt berechnen
    N = length(s);
    dt = zeros(1, N-1);

    for k = 1:N-1

        ds = s(k+1) - s(k);

        v1 = sdFinal(k);
        v2 = sdFinal(k+1);

        if (v1+v2) < 1e-10
            dt(k) = 0;

        else
            dt(k) = 2 * ds / (v1 + v2);
        end

    end

    % Zeitachse
    tt = [0, cumsum(dt)];

    % Gelenkposition
    qt = path.q;

    % Gelenkgeschwindigkeit aus TOPP
    qdt = zeros(size(qt));

    for j = 1:size(qt, 1)
        qdt(j, :) = path.dqds(j, :) .* sdFinal;
    end

    % Bahnbeschleunigung sdd
    sdd = zeros(size(sdFinal));

    for k = 1:length(sdFinal)-1

        ds = s(k+1) - s(k);

        if ds > 1e-12
            sdd(k) = (sdFinal(k+1)^2 - sdFinal(k)^2) / (2 * ds);
        end

    end

    sdd(end) = sdd(end-1);

    % Gelenkbeschleunigung
    qddt = zeros(size(qt));

    for j = 1:size(qt, 1)
        qddt(j, :) = path.dqds(j, :) .* sdd + path.d2qds2(j, :) .* sdFinal.^2;
    end

end
