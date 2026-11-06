% toppTimeScaling
% Zeitoptimierung einer Gelenkbahn mit Forward-/Backward-TOPP.
%
% INPUT:
%   q             nJoints x N Gelenkwinkel [rad]
%   vellim        nJoints x 2 Geschwindigkeitsgrenzen [rad/s]
%                   [min max] 
%   accellim      nJoints x 2 Beschleunigungsgrenzen [rad/s²]
%                   [min max]
%   safetyFactor  Sicherheitsfaktor (Default 1.0)
%   startVelocity Anfangsgeschwindigkeit (Default 0)
%   endVelocity   Endgeschwindigkeit (Default 0)
%
% OUTPUT:
%   qt            Gelenkwinkel
%   qdt           Gelenkgeschwindigkeit
%   qddt          Gelenkbeschleunigung
%   tt            Zeit
%   info          zusätzliche Informationen

function [qt, qdt, qddt, tt, info] = toppTimeScaling(q, vellim, accellim, options)

    % Argumente mit Options für safetyFactor, startVelocity, endVelocity, da Übergabe optional
    arguments
        q
        vellim
        accellim
        options.safetyFactor = 1.0
        options.startVelocity = 0.0
        options.endVelocity = 0.0
    end

    % Optionale Parameter aus Struktur holen
    safetyFactor = options.safetyFactor;
    startVelocity = options.startVelocity;
    endVelocity = options.endVelocity;

    % Grenzen skalieren
    vellimSafe = vellim * safetyFactor;
    accellimSafe = accellim * safetyFactor;

    % Bahn parametrisieren
    path = parameterizePath(q);

    % Geschwindigkeitsprofil
    sdMax = velocityLimit(path, vellimSafe);

    % Forward Pass
    forward = forwardIntegrator(path, sdMax, accellimSafe, startVelocity);

    % Backward Pass
    backward = backwardIntegrator(path, sdMax, accellimSafe, endVelocity);

    % Profile kombinieren
    [qt, qdt, qddt, tt, sdFinal] = mergeProfiles(path, forward, backward);

    % Grenzprüfung, ob Algorithmus funktioniert hat und keine Überschreitungen passiert sind
    maxVel = max(abs(qdt), [], 2);
    maxAcc = max(abs(qddt), [], 2);

    velViolation = max(maxVel - vellim(:, 2));
    accViolation = max(maxAcc - accellim(:, 2));

    if velViolation > 1e-6
        warning('Geschwindigkeitsgrenze überschritten: %.4f rad/s', velViolation);
    end

    if accViolation > 1e-6
        warning('Beschleunigungsgrenze überschritten: %.4f rad/s²', accViolation);
    end

    % Informationen zurückgeben
    info.path = path;
    info.forward = forward;
    info.backward = backward;
    info.sdFinal = sdFinal;
    info.maxVelocity = maxVel;
    info.maxAcceleration = maxAcc;
    info.totalTime = tt(end);
    
end