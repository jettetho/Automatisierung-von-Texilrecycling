%% Deltarobotersimulation für DeltaroboterSimscape_V1.slx in gleichem Ordner
% Simulation für komplette PA/BA mit Aufteilung der Funktionen in eigenen
% Dateien für bessere Lesbarkeit

clear all;
close all;
clc;

% Funktionspfad hinzufügen

addpath ./Funktionen/

%% Motor und Regler auswählen

%mot = "EC-90";
mot = "Cubemars";

%% Plots und Debuganzeigen einschalten
debug = 0;


%% Zeitoffset definieren (verschiebt den 1. Placepunkt um diese Zeit nach hinten (eigentlich immer 0))
timeOffset = 0.0;


%% Deltaroboter initialisieren

[dimensions, motionLimits] = deltaroboter();

% Offset in X- und Y-Richtung
deltaOffsetX = 0.04;
deltaOffsetY = 0.28;

% damit Arbeitsbereich in Mitte der Pick und Placepositionen sind
deltamitte1 = -0.09;

% Deltaroboter von Koordinatensystemnullpunkt verschieben (Simulink)
Nullpunkttransformation1 = [deltamitte1, 0.14, dimensions.Nullpunktverschiebung+0.055];
Nullpunkttransformation2 = Nullpunkttransformation1 + [deltaOffsetX, deltaOffsetY, 0.0];
deltamitte2 = Nullpunkttransformation2(1);
Nullpunkttransformation3 = Nullpunkttransformation2 + [deltaOffsetX, deltaOffsetY, 0.0];
deltamitte3 = Nullpunkttransformation3(1);


%% Regler, Motor, Getriebe initialisieren
if mot == "EC-90"
    geardata = initGear(mot);
elseif mot == "Cubemars"
    geardata = initGear(mot);
end

[regler, motormodell, motordata] = initRegler(mot, debug);



%% Pickpositionen zufällig erstellen
for i = 1:2
    pick{i} = zeros([11, 4]);

    % 11 Stücke mit 30x30 mm ohne Überlappung zufällig anordnen
    pos = zufallsPositionen(size(pick{i}, 1), 0.03, 0.03, -0.28 + (i-1)*deltaOffsetX, -0.025, -0.1, 0.1);
    pick{i}(:,1) = pos(:,1);
    pick{i}(:,2) = pos(:,2);

    pick{i}(:,4) = randi([-45, 45], size(pick{i}, 1), 1); % c-Achse
    pick{i}(:,4) = rad2deg(unwrap(deg2rad(pick{i}(:,4)))); % Drehachse kontinuierlich machen
end

% Pickpositionen nach ähnlichsten Abständen sortieren
%[pick1, pick2] = sortPick(pick{1}, pick{2});

% Pickpositionen der Diagonale entlang sortieren
pick1 = sortdiagonal(pick{1});
pick2 = sortdiagonal(pick{2});


pick1 = pick1 - [deltamitte1, 0, 0, 0];
pick2 = pick2 - [deltamitte2, 0, 0, 0];




%% Eine Reihe berechnen für Roboter

% Eine Reihe berechnen
[motor11, motor12, motor13, drehachse1, T1, pickTime1, placeTime1] = eineReihe(pick1, deltamitte1, 1, 'timeOffset', timeOffset, 'debug', debug);
[motor21, motor22, motor23, drehachse2, T2, pickTime2, placeTime2] = eineReihe(pick2, deltamitte2, 2, 'timeOffset', timeOffset, 'debug', debug);


% Endzeit
%T = T1(end);
T = max([T1(:); T2(:)]);

% Trajektorien gleich lange machen
[T1, motor11, motor12, motor13, drehachse1] = insertTrajectory(T1, motor11, motor12, motor13, drehachse1, T1(end), T);
[T2, motor21, motor22, motor23, drehachse2] = insertTrajectory(T2, motor21, motor22, motor23, drehachse2, T2(end), T);

