% Funktion, welche eine Reihe komplett anordnet mit korrekter
% Transformation je nach Roboternummer
%
% INPUT:
%   pick        Pickpunkte Nx4 [x, y, z, c] (in der jetzigen Konfiguration min 11)
%   deltamitte  Mittelpunktverschiebung des Koordinatiensystem ins Roboterkoordinatensystems in x-Richtung
%   roboter     Nummer des Roboters, für welchen die Punkte berechnet werden sollten
%   timeOffset  optionaler TimeOffset
%   debug       optionale Debug- und Plotanzeigen
%
% OUTPUT:
%   motor1      Trajektorie Motor 1
%   motor2      Trajektorie Motor 2
%   motor3      Trajektorie Motor 3
%   drehachse   Trajektorie Drehachse
%   T           Zeitvektor
%   pickTime    alle Pickzeitpunkte
%   placeTime   alle Placezeitpunkte

function [motor1, motor2, motor3, drehachse, T, pickTime, placeTime] = eineReihe(pick, deltamitte, roboter, options)
    
    arguments
        pick 
        deltamitte 
        roboter 
        options.timeOffset = 0;
        options.debug = 0;
    end

    timeOffset = options.timeOffset;
    debug = options.debug;

    % Deltaroboter initialisieren
    [~, motionLimits] = deltaroboter;

    % deltaPick (1. Mal), deltaPickNext (weitere Male) und deltaPlace (1. Mal), deltaPlaceNext (weitere Male) definieren (in Sekunden)
    deltaPick = 0.15;
    deltaPickNext = 0.4;
    deltaPlace = 0.4;
    deltaPlaceNext = 0.2;


    % Placepositionen definieren 
    % 30x30mm mit 5mm Überlappung immer Mittelpunkte
    % Placepunkte sind nach Roboter um 25.3mm versetzt
    % Punkte in Meter / Grad [x, y, z, c]
    place = zeros([11, 4]);
    
    for i = 1:size(place, 1)
        
        % Anordung von y+ zu y-, dadurch überlappen sich alle Stücke in die gleiche Richtung
        place(i, :) = [0.05 + (roboter-1) * 0.025, (i-1) * 0.0253, 0.0, 0.0]; % immer 25.3mm Breite
    
    end
    
    place = place - [deltamitte, 0.125, 0, 0]; % Nullpunkt in Mitte verschieben 



    
    %% Simulation berechnen

    for i = 1:size(place, 1)
        %% Placepunkte
        % Placepunkt mit konstanter Förderbandgeschwindigkeit verschieben
        if i == 1
            place(i, :) = pointTransformation(place(i, :), timeOffset + deltaPlace, motionLimits.vBPlace);
        else
            place(i, :) = pointTransformation(place(i, :), timeOffset + deltaPlaceNext, motionLimits.vBPlace);
        end

        % Placepunkte um 180° drehen falls Roboter 2 oder 4 gewählt
        if roboter == 2 || roboter == 4
            place(i, :) = rotate180(place(i, :));
        end
        
        %% Pickpunkte
        % Pickpunkte mit konstanter Förderbandgeschwindigkeit verschieben
        if i > 1 && i < size(place, 1)
            % aktuelle Pickposition verschieben um abgelaufene deltaZeit,
            % nächste Pickposition verschieben um timeOffset + deltaPickNext
            pick(i, :) = pointTransformation(pick(i, :), (timeOffset-TAll{i-1}(end)), motionLimits.vBPick);
            pick(i+1, :) = pointTransformation(pick(i+1, :), (timeOffset + deltaPickNext), motionLimits.vBPick);
            
        elseif i == 1
            % aktuelle Pickposition verschieben um deltaPick,
            % nächste Pickposition verschieben um timeOffset + deltaPickNext
            pick(i, :) = pointTransformation(pick(i, :), deltaPick, motionLimits.vBPick);
            pick(i+1, :) = pointTransformation(pick(i+1, :), (timeOffset + deltaPickNext + 0.1), motionLimits.vBPick);
        
        elseif i == size(pick, 1)
            pick(i, :) = pointTransformation(pick(i, :), (timeOffset-TAll{i-1}(end)), motionLimits.vBPick);
        end
           
        % Pickpunkte um 180° drehen falls Roboter 2 oder 4 gewählt
        if roboter == 2 || roboter == 4
            robPick = rotate180(pick);
        else
            robPick = pick;
        end
        
            
        %% Trajektorie berechnen
        if i == 1

            [motor1All{i}, motor2All{i}, motor3All{i}, drehachseAll{i}, TAll{i}, pickTimeAll{i}, placeTimeAll{i}] = einZyklus(robPick(i,:), place(i,:), roboter, 'timeOffset', timeOffset, 'pickNachher', robPick(i+1,:), 'debug', debug);

        elseif i == size(pick, 1)

            [motor1All{i}, motor2All{i}, motor3All{i}, drehachseAll{i}, TAll{i}, pickTimeAll{i}, placeTimeAll{i}] = einZyklus(robPick(i,:), place(i,:), roboter, 'timeOffset', timeOffset,'pickVorher', robPick(i-1,:), 'debug', debug);

        else

           [motor1All{i}, motor2All{i}, motor3All{i}, drehachseAll{i}, TAll{i}, pickTimeAll{i}, placeTimeAll{i}] = einZyklus(robPick(i,:), place(i,:), roboter, 'timeOffset', timeOffset, 'pickVorher', robPick(i-1,:), 'pickNachher', robPick(i+1,:), 'debug', debug);

        end
    
        timeOffset = TAll{i}(end);
    
    end
    
    
    %% Gesamtbahn
    
    motor1 = motor1All{1};
    motor2 = motor2All{1};
    motor3 = motor3All{1};
    drehachse = drehachseAll{1};
    T = TAll{1};
    pickTime = pickTimeAll{1};
    placeTime = placeTimeAll{1};
    
    % Weitere Segmente anhängen, wobei der erste Punkt
    % wegen des doppelten Zeitwerts entfernt wird
    for k = 2:length(motor1All)
    
        motor1 = [motor1; motor1All{k}(2:end, :)];
        motor2 = [motor2; motor2All{k}(2:end, :)];
        motor3 = [motor3; motor3All{k}(2:end, :)];
        drehachse = [drehachse; drehachseAll{k}(2:end, :)];
        T = [T; TAll{k}(2:end, :)];
        pickTime = [pickTime; pickTimeAll{k}];
        placeTime = [placeTime; placeTimeAll{k}];
    
    end


end