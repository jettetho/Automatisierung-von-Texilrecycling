% Generiert die Deltaroboter Dimensionen in Meter und 
% Geschwindigkeits- und Beschleunigungsgrenzen (Eingabe der Werte 
% in deg/s und deg/s^2)
% und die Förderbandgeschwindigkeiten
%
% OUTPUT:
%   deltaroboter        Dimensionen des Deltaroboter
%   motionLimits        Bewegungslimiten des Deltaroboters und des Förderbandes

function [deltaroboter, motionLimits] = deltaroboter()

    % Deltaroboter Dimensionen in Meter und 
    deltaroboter.Oberarmlaenge = 0.141; %0.140;              % Oberarmlänge
    deltaroboter.Oberarmradius = 0.0125;             % Oberarmradius
    deltaroboter.Unterarmlaenge = 0.235; %0.234;             % Unterarmlänge
    deltaroboter.Unterarmradius = 0.006;             % Unterarmradius
    deltaroboter.Basisradius = 0.083; %0.084;                % Basisradius
    deltaroboter.Effektorradius = 0.030; %0.044;             % Effektorradius x-Komponente
    deltaroboter.Nullpunktverschiebung = 0.180;      % Abstand (Höhe) zwischen Basis und Effektor
    deltaroboter.Armabstand = 0.020;                 % Halber Unterarmabstand
    deltaroboter.kugelgelenk = 0.010;                % Kugelgelenkradius
    deltaroboter.theta = deg2rad([0; -120; -240]);   % 0°, -120°, -240° für inverse Kinematik
    deltaroboter.dichteOberarm = 500;                % Dichte Oberarm  [Kilogramm/m^3]
    deltaroboter.dichteUnterarm = 500;               % Dichte Unterarm  [Kilogramm/m^3]

    % Geschwindigkeits und Beschleunigungsgrenzen Eingabe in deg/s und deg/s^2
    motionLimits.vellim = deg2rad([ ...
        [-1000, 1000]; ...
        [-1000, 1000]; ...
        [-1000, 1000]; ...
        [-1800, 1800] ...  % Drehachse
    ]);

    motionLimits.accellim = deg2rad([ ...
        [-28000, 28000]; ...
        [-28000, 28000]; ...
        [-28000, 28000]; ...
        [-25000, 25000] ... % Drehachse
    ]);

    % Sicherheitsgrenze
    motionLimits.safety = 0.9;

    % für Punktverschiebung
    % reale Förderbandgeschwindigkeit
    motionLimits.vBPick = [0.0, -0.015, 0.0];
    motionLimits.vBPlace = [0.004, 0.0, 0.0];

    % für Positionsberechnung
    % Förderband-Geschwindigkeiten in m/s (n-mal schneller, damit allfälliges Aufholen möglich)
    motionLimits.vBandPick = motionLimits.vBPick * 1.5;
    motionLimits.vBandPlace = motionLimits.vBPlace * 2;

    % Förderband-Nachfahrzeit in Sekunden
    motionLimits.dt = 0.05;
    
end
