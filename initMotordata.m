% Funktion, welche die Motordaten eines bestimmten Motors initialisiert
%
% INPUT:
%   mot           richtige Motorparameter auswählen
% OUTPUT: 
%   motordata     Motordaten

function motordata = initMotordata(mot)
    
    if mot == "EC-90"
        motordata.km = 0.0712;              % km in Nm/A
        motordata.J = 3170e-7;              % J in kgm2
        motordata.m = 0.635;                % Masse in kg
        motordata.L = 0.232e-3;             % L in H
        motordata.R = 0.213;                % R in Ohm
        motordata.mechTimeconst = 0.0133;   % T in Sekunden
        motordata.radius = 0.045;           % Radius in m
        motordata.hoehe = 0.0274;           % Höhe in m
        motordata.Umax = 24;                % Maximalspannung in V
        motordata.Imax = 6.44;              % Maximalstrom in A

    elseif mot == "Cubemars"
        motordata.km = 0.135;               % km in Nm/A
        motordata.J = 243.5e-7;              % J in kgm2
        motordata.m = 0.380;                % Masse in kg
        motordata.L = 0.676e-3;             % L in H
        motordata.R = 0.595;                % R in Ohm
        %motordata.mechTimeconst = 0.0133;   % T in Sekunden
        motordata.radius = 0.0395;           % Radius in m
        motordata.hoehe = 0.043;           % Höhe in m
        motordata.Umax = 48;                % Maximalspannung in V
        motordata.Imax = 11.2;              % Maximalstrom in A

    end
        
end