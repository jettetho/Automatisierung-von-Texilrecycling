% inverse Kinematik für alle 3 Deltaroboterarme
%
% INPUT:
%   x               x-Position(en) 1xN
%   y               y-Position(en) 1xN
%   z               z-Position(en) 1xN
%   theta           Drehwinkel 3x1
%   dimensions      Deltaroboterdimensionen aus deltaroboter.m
%
% OUTPUT:
%   alpha           Motorwinkel (mit -unwrap) 3xN

function alpha = inverskinematik(x, y, z, theta, dimensions)
    
    % Parameter in Meter
    Rb = dimensions.Basisradius;
    Re = dimensions.Effektorradius;
    Lo = dimensions.Oberarmlaenge;
    Lu = dimensions.Unterarmlaenge;

    % Höhe zwischen Effektor und Basis
    zBase = dimensions.Nullpunktverschiebung;
    
    % Berechnung der Z-Höhe (senkrechter Abstand zwischen Basis und Effektor)
    h = zBase - z;
   
    % Punkt auf Arm-Ebene rotieren
    xr = x .* cos(theta) - y .* sin(theta);
    yr = x .* sin(theta) + y .* cos(theta);

    % horizontaler Abstand zwischen Basisgelenk und Effektorgelenk bestimmen
    r = xr + Re - Rb;
    
    % Länge von Effektorgelenk zu Motor
    b = sqrt(h.^2 + r.^2);

    % Projektion Unteraram auf Motorebene
    LuEff = sqrt(Lu^2 - yr.^2);
    
    % Winkel zwischen 0 und -pi (Winkel zwischen h und r)
    delta = atan2(-h, r);

    % Winkel zwischen 0 und pi (Winkel Oberarm und Diagonalen von Motor- zu Effektorgelenk)
    gamma = acos((Lo^2 + b.^2 - LuEff.^2) ./ (2 * Lo * b));

    % Winkel zwischen -pi/2 und pi/2 (Winkel von der horizontalen zu Oberarm)
    alpha = delta + gamma;

    % Winkel entrollen und Vorzeichen der Motoren berücksichtigen
    alpha = -unwrap(alpha, [], 2);

end