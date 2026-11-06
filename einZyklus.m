% Funktion, welche einen kompletten Zyklus berechnet in Abhängigkeit,
% welche Argumente alles übergeben werden.
%
% INPUT:
%   pick                Pickposition (Punkt in Meter / Grad [x, y, z, c])
%   place               Placeposition (Punkt in Meter / Grad [x, y, z, c])
%   roboter             Nummer des Roboters, für welchen die Punkte berechnet werden sollten
%   timeOffset (opt)    Zeitoffset 
%   pickNachher (opt)   nächster Pick (Punkt in Meter / Grad [x, y, z, c])
%   pickVorher (opt)    vorheriger Pick (Punkt in Meter / Grad [x, y, z, c])
%   debug (opt)         optionale Debug- und Plotanzeigen
%
% OUTPUT:
%   motor1              Motor 1 Gelenkwinkel
%   motor2              Motor 2 Gelenkwinkel
%   motor3              Motor 3 Gelenkwinkel
%   drehachse           Drehachswinkel
%   T                   Zeitvektor
%   pickTime            Zeitpunkt des Greifens
%   placeTime           Zeitpunkt des Ablegens

function [motor1, motor2, motor3, drehachse, T, pickTime, placeTime] = einZyklus(pick, place, roboter, options)
    
    % Argumente mit Options für pickNext und picklast, da Übergabe optional
    arguments
        pick
        place
        roboter
        options.timeOffset = 0.0;
        options.pickNachher = [];
        options.pickVorher = [];
        options.debug = 0;
    end
    
    % Optionale Parameter aus Struktur holen
    timeOffset = options.timeOffset;
    pickNachher = options.pickNachher;
    pickVorher = options.pickVorher;
    debug = options.debug;

    %% Deltaroboter initialisieren

    [dimensions, motionLimits] = deltaroboter;
    
    
    %% Positionen bestimmen

    pos = positions(pick, place, motionLimits.vBandPick, motionLimits.vBandPlace, motionLimits.dt, roboter, "pickVorher", pickVorher, "pickNachher", pickNachher);


    %% Segmente aus Positionen machen
    
    segmentData = segments(pos);
    
    
    %% Trajektorienplanung
    
    [qTime, qdTime, qddTime, tOut, ~, ~] = trajectory(segmentData, dimensions, motionLimits, "timeOffset", timeOffset, 'debug', debug);
  
    
    %% Trajektorie mit konstantem dt erzeugen
    
    [qTimeUniform, qdTimeUniform, qddTimeUniform, tOutUniform] = resampleTrajectory(qTime, qdTime, qddTime, tOut);
    
    
    %% definierter Pick- und Placezeitpunkt bestimmen
    
    pickTime = definedPositiontime(qTimeUniform, tOutUniform, pick, dimensions)
    placeTime = definedPositiontime(qTimeUniform, tOutUniform, place, dimensions)
    
    
    %% Simscape-Format machen
    
    [motor1, motor2, motor3, drehachse, T] = simulation(qTimeUniform, tOutUniform);


    %% Plot
    
    if debug
        plotTrajectory(qTimeUniform, qdTimeUniform, qddTimeUniform, tOutUniform, motionLimits.vellim, motionLimits.accellim);
    end

end