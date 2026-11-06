% Berechnet das maximale Geschwindigkeitsprofil in Rückwärtsrichtung
% nach dem TOPP-Ansatz.
%
% INPUT:
%   path          Struktur aus parameterizePath()
%   sdMax         maximale Bahngeschwindigkeit
%   accellim      Gelenkbeschleunigungsgrenzen [rad/s²]
%   endVelocity   Endgeschwindigkeit
%
% OUTPUT:
%   profile       Struktur mit:
%                   s     Bogenlänge
%                   sd    Bahngeschwindigkeit
%                   sdd   Bahnbeschleunigung

function profile = backwardIntegrator(path, sdMax, accellim, endVelocity)

    % Anzahl Punkte
    N = length(path.s);
    nJoints = size(path.q, 1);

    % Speicher
    sd = zeros(1, N);
    sdd = zeros(1, N);

    % Endbedingung (Endgeschwindigkeit)
    sd(end) = endVelocity;

    % Rückwärtsintegration
    for k = N-1:-1:1

        ds = path.s(k+1) - path.s(k);

        currentSd = sd(k+1);

        % maximale negative Beschleunigung bestimmen
        sddMin = -inf;

        for j = 1:nJoints

            qS = path.dqds(j, k);
            qSs = path.d2qds2(j, k);

            if abs(qS) < 1e-12
                continue
            end
            
            % qdd = qS*sdd + qSs*sd^2
            bias = qSs * currentSd^2;

            if qS > 0
                limit = (accellim(j, 1) - bias) / qS;

            else
                limit = (accellim(j, 2) - bias) / qS;
            end

            sddMin = max(sddMin, limit);

        end

        if ~isfinite(sddMin)
            sddMin = 0.0;
        end
            
        % x = sd²
        xCurrent = currentSd^2;

        % Rückwärtsintegration
        xPrev = xCurrent - 2.0 * sddMin * ds;

        % Numerische Sicherheit
        xPrev = max(xPrev, 0.0);

        sdPrev = sqrt(xPrev);

        % Geschwindigkeitslimit
        sd(k) = min(sdPrev, sdMax(k));

        sdd(k) = sddMin;

    end

    % letzter Beschleunigungswert
    sdd(end) = sdd(end-1);

    % Ausgabe
    profile.s = path.s;
    profile.sd = sd;
    profile.sdd = sdd;

end
