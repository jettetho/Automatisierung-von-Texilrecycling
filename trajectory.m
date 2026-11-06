% Erzeugt eine Trajektorie aus den Segmentspunkten und gibt diese zeitoptimiert zurück.
%
% INPUT:
%   segments            Segmente aus segments()
%   dimensions          Deltaroboterdimensionen aus Deltaroboter.m
%   motionLimits        Deltarobotermotorgrenzen aus Deltaroboter.m
%   timeOffset          Offset-Zeit (Default 0)
%   debug               Zusätzliche Anzeigen (Default 0)
%
% OUTPUT:
%   qTime               Trajektorie
%   qdTime              Geschwindigkeit
%   qddTime             Beschleunigung
%   tOut                Zeit
%   trajXYZAll          Trajektorien x,y,z
%   motorAll            Motorwinkel

function [qTime, qdTime, qddTime, tOut, trajXYZAll, motorAll] = trajectory(segments, dimensions, motionLimits, options)

    % Argument mit Options für Timeoffset, da Übergabe optional
    arguments
        segments
        dimensions
        motionLimits
        options.timeOffset = 0.0
        options.debug = 0.0
    end

    % Optionale Parameter aus Struktur holen
    timeOffset = options.timeOffset;
    debug = options.debug;

    % Segmente einzeln bearbeiten: Spline -> IK -> Zeitoptimierung

    % Wenn das erste Segment keine gültige Rotation hat, wird sie auf 0 gesetzt
    lastRot = 0.0;

    trajXYZAll = {};
    motorAll = {};

    qTimeAll = {};
    qdTimeAll = {};
    qddTimeAll = {};
    tAll = {};

    for k = 1:length(segments)
        
        if debug
            fprintf('Bearbeite Segment %d/%d\n',k,length(segments));
        end

        % XYZ Wegpunkte
        waypoints = segments{k}(:, 1:3).';

        % XYZ Randgeschwindigkeit bestimmen
        xyzVelStart = segments{k}(1, 6:8);
        xyzVelEnd = segments{k}(end, 6:8);

%%      Spline erzeugen
        % Differenzen zwischen aufeinanderfolgenden Punkten
        diffPoints = diff(waypoints, 1, 2);
        
        % Abstand zwischen den Punkten
        distances = vecnorm(diffPoints, 2, 1);
        
        % Kumulierte Distanz (Spline-Parameter)
        sPoints = [0 cumsum(distances)];


        % Anfangs- und Endgeschwindigkeits-Einheitsvektor
        if norm(xyzVelStart) ~= 0
            dPdsStart = einheitsvektor(xyzVelStart);
        else
            dPdsStart = xyzVelStart;
        end

        if norm(xyzVelEnd) ~= 0
            dPdsEnd = einheitsvektor(xyzVelEnd);
        else
            dPdsEnd = xyzVelEnd;
        end


        % Kubischer Spline für Trajektorie, damit kann ich die Geschwindigkeit vorgeben (1. Ableitung des Splines)
        % spline = csape(sPoints, waypoints,'clamped', [dPdsStart(:), dPdsEnd(:)]);

        
        % Kubischer Spline für Trajektorie, damit ist die 2. Ableitung = 0
        spline = csape(sPoints, waypoints, 'variational');


        % Bahnlänge bestimmen (zuerst mit 1000 Zwischenpunkten)
        sTemp = linspace(sPoints(1), sPoints(end), 1000);

        xyzTemp = ppval(spline, sTemp);

        splineLength = sum(vecnorm(diff(xyzTemp,1,2),2,1));


        % gewünschte Auflösung 1 mm
        aufl = 0.001;

        N = max(50, ceil(splineLength / aufl));

%%      Spline mit gewünschter Auflösung auswerten (ungefähr gleicher Abstand zwischen 2 Punkten)
        s = linspace(sPoints(1), sPoints(end), N);

        xyz =  ppval(spline, s);

   
        trajXYZAll{k} = xyz;


%%      Standard: keine Bewegung (Motoren stehen still)
        sdXYZStart = 0.0;
        sdXYZEnd = 0.0;

        % Anfangs und Endgeschwindigkeit entlang der Bahn bestimmen
        if ~any(isnan(xyzVelStart))

            % Projektion XYZ-Geschwindigkeit auf die Bahnrichtung -> Geschwindigkeit ist jetzt ein Skalar in Bahnrichtung
            if norm(dPdsStart) > 1e-12
                sdXYZStart = dot(xyzVelStart, dPdsStart);
            else
                sdXYZStart = 0.0;
            end
        end

        if ~any(isnan(xyzVelEnd))

            % Projektion XYZ-Geschwindigkeit auf Bahnrichtung -> Geschwindigkeit ist jetzt ein Skalar in Bahnrichtung
            if norm(dPdsEnd) > 1e-12
                sdXYZEnd = dot(xyzVelEnd, dPdsEnd);
            else
                sdXYZEnd = 0.0;
            end
        end

%%      Inverse Kinematik
        motor = zeros(4, N);

        x = xyz(1, :);
        y = xyz(2, :);
        z = xyz(3, :);

        motor(1:3, :) = inverskinematik(x, y, z, dimensions.theta, dimensions);


%%      Drehachse ergänzen
        rotValues = segments{k}(:, 4);
        validRot = ~isnan(rotValues);
        
        if any(validRot)
            rotPoints = deg2rad(rotValues(validRot));
            rotTPoints = sPoints(validRot);

            if isscalar(rotPoints)
                motor(4, :) = rotPoints(1);
                lastRot = rotPoints(1);

            else       % -> Es wird rotiert
                % Kubischer für die Drehachse, damit kann ich die Geschwindigkeit vorgeben (1. Ableitung des Splines)
                %rotSpline = csape(rotTPoints, rotPoints,'complete', [0, 0]);
                
                % Kubischer Spline für Trajektorie, damit ist die 2. Ableitung = 0
                rotSpline = csape(rotTPoints, rotPoints,'variational');
               

                motor(4, :) = ppval(rotSpline, s);

                % letzten Winkel speichern
                lastRot = rotPoints(end);
            end

        else
            % Keine Rotation vorgegeben: letzten gültigen Winkel beibehalten
            motor(4, :) = lastRot;
        end


%%      Geschwindigkeit entlang der Bahn im Motorraum berechnen (Motorbahnbogenlänge)
        motorDiff = diff(motor, 1, 2);
        motorDs = vecnorm(motorDiff, 2, 1);
        motorS = [0 cumsum(motorDs)];

        % Motorweg / xyz-Weg (rad/m)
        dmotorDs = gradient(motorS, s);

        % XYZ-Geschwindigkeit umrechnen in Motorgeschwindigkeit (m/s * rad/m = rad/s)
        sdStart = sdXYZStart * dmotorDs(1);
        sdEnd = sdXYZEnd * dmotorDs(end);

        % Nur vorwärts entlang der Bahn
        sdStart = max(0.0, sdStart);
        sdEnd = max(0.0, sdEnd);


%%      TOPP Zeitoptimierung oder konstante Geschwindigkeit

        % Förderband erkennen
        xyzSync = false;
        tol = 1e-9;

        % Förderband ist dann wenn vorher 0.3 Standzeit ist und nachher 0.5 und die Geschwindigkeiten nicht 0 sind
        if abs(segments{k}(1, 5) - 0.3) < tol && abs(segments{k}(end, 5) - 0.5) < tol && norm(segments{k}(1, 6:8)) ~= 0 && norm(segments{k}(end, 6:8)) ~= 0
            xyzSync = true;
        end


        % Profil berechnen
        if xyzSync
            % Förderbandsegment
            if debug
                fprintf('Förderbandsegment\n');
            end

            % Mittlere Geschwindigkeit entlang des Förderbandes
            sdConst = mean([sdStart, sdEnd]);

            % Konstantes Geschwindigkeitsprofil erzeugen
            [qt, qdt, qddt, tt] = constVelocity(motor, sdConst);

        else
            % TOPP (mit vorgegebenen Geschwindigkeits- und Beschleunigungsgrenzen möglichst schnell die Trajektorie abfahren)
            [qt, qdt, qddt, tt, ~] = toppTimeScaling(motor, motionLimits.vellim, motionLimits.accellim, "safetyFactor", motionLimits.safety, "startVelocity", sdStart, "endVelocity", sdEnd);
        end


        % Zeit anhängen
        tt = tt + timeOffset;

        timeOffset = tt(end);

        % Ergebnisse speichern
        qTimeAll{k} = qt;
        qdTimeAll{k} = qdt;
        qddTimeAll{k} = qddt;
        tAll{k} = tt;

        % Motorbahn speichern
        motorAll{k} = motor;
    end


% Gesamtbahn
qTime = qTimeAll{1};
qdTime = qdTimeAll{1};
qddTime = qddTimeAll{1};
tOut = tAll{1};

% Weitere Segmente anhängen, wobei der erste Punkt
% wegen des doppelten Zeitwerts entfernt wird
for k = 2:length(qTimeAll)

    qTime = [qTime, qTimeAll{k}(:, 2:end)];
    qdTime = [qdTime, qdTimeAll{k}(:, 2:end)];
    qddTime = [qddTime, qddTimeAll{k}(:, 2:end)];
    tOut = [tOut, tAll{k}(2:end)];

end

    fprintf('\nGesamtzeit: %.3f s\n', tOut(end));

end
