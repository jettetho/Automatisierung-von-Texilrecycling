% Berechnet die maximale Pfadgeschwindigkeit sd an jedem Pfadpunkt
%
% INPUT:
%   path        Struktur aus parameterizePath()
%   vellim      Geschwindigkeitsgrenzen
%
% OUTPUT:
%   sdMax       Maximale Bahngeschwindigkeit

function sdMax = velocityLimit(path, vellim)

    N = length(path.s);
    m = size(path.q, 1);

    sdMax = inf(1, N);

    for k = 1:N

        vmax = inf;

        for j = 1:m

            qS = path.dqds(j, k);

            if abs(qS) < 1e-12
                continue
            end

            if qS > 0
                limit = vellim(j, 2) / qS;
            else
                limit = vellim(j, 1) / qS;
            end

            vmax = min(vmax, limit);
        end

        sdMax(k) = max(0.0, vmax);

    end