% Funktion, welches die Getriebedaten initialisiert
%
% INPUT:
%   mot         definierter Motor
% OUTPUT:
%   geardata    Getriebedaten

function geardata = initGear(mot)
    
    if mot == "EC-90"
        geardata.z1 = 13;
        geardata.z2 = 80;
        geardata.i = geardata.z2/geardata.z1;
        geardata.modul = 0.001;     % Modul in Meter
        geardata.ritzelRadius = (geardata.z1 * geardata.modul) / 2;
        geardata.antriebRadius = (geardata.z2 * geardata.modul) / 2;
        geardata.achsabstand = geardata.modul * (geardata.z1 + geardata.z2) / 2;
        geardata.zahnbreite = 0.015;    % Breite in Meter
        geardata.masse = 7800;      % Masse in kg/m3

    elseif mot == "Cubemars"
        geardata.i = 6;
        geardata.antriebRadius = 0.0125;
        geardata.zahnbreite = 0.015;
        geardata.masse = 7800;      % Masse in kg/m3
        geardata.achsabstand = 0.0001;
    end

end