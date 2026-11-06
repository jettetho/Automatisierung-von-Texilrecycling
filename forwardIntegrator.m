% Berechnet das maximale Geschwindigkeitsprofil in Vorwärtsrichtung
% nach dem TOPP-Ansatz.
%
% INPUT:
%   path          Struktur aus parameterizePath()
%   sdMax         maximale Bahngeschwindigkeit
%   accellim      Gelenkbeschleunigungsgrenzen [rad/s²]
%   startVelocity Startgeschwindigkeit
%
% OUTPUT:
%    profile      Struktur mit:
%                   s     Bogenlänge
%                   sd    Bahngeschwindigkeit
%                   sdd   Bahnbeschleunigung

function profile = forwardIntegrator(path, sdMax, accellim, startVelocity)

    % Anzahl Punkte
    N = length(path.s);
    nJoints = size(path.q, 1);

    % Speicher
    sd = zeros(1, N);
    sdd = zeros(1, N);

    % Startbedingung (Anfangsgeschwindigkeit)
    sd(1) = startVelocity;

    % Forward Integration
    for k = 1:N-1

        ds = path.s(k+1) - path.s(k);

        % aktuelle Bahngeschwindigkeit
        currentSd = sd(k);

        % maximale Beschleunigung bestimmen
        sddMax = inf;

        for j = 1:nJoints

            qS = path.dqds(j, k);
            qSs = path.d2qds2(j, k);

            if abs(qS) < 1e-12
                continue
            end

            % qdd = qS*sdd + qSs*sd^2
            bias = qSs * currentSd^2;

            if qS > 0
                limit = (accellim(j, 2) - bias) / qS;
            else
                limit = (accellim(j, 1) - bias) / qS;
            end

            sddMax = min(sddMax, limit);

        end

        if ~isfinite(sddMax)
            sddMax = 0.0;
        end

        % x = sd²
        xCurrent = currentSd^2;

        % Forward Integration
        xNext = xCurrent + 2.0 * sddMax * ds;

        % Numerische Sicherheit
        xNext = max(xNext, 0.0);

        sdNew = sqrt(xNext);

        % Geschwindigkeitslimit
        sd(k+1) = min(sdNew, sdMax(k+1));

        sdd(k) = sddMax;

    end

    % letzter Beschleunigungswert
    sdd(end) = sdd(end-1);

    % Ausgabe
    profile.s = path.s;
    profile.sd = sd;
    profile.sdd = sdd;
    
end