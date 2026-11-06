% Funktion, welche einen Punkt um eine bestimmte Zeit und Geschwindigkeit
% weiterverschiebt und wieder zurückgibt
% (Translation mit konstanter Geschwindigkeit)
%
% INPUT:
%   points      Punkte 1x4  [x, y, z, c]
%   time        Zeit skalar
%   velocity    Geschwindigkeit 1x3 [vx, vy, vz]
%
% OUTPUT:
%   points      verschobene Punkte

function points = pointTransformation(points, time, velocity)
    
    points(:, 1:3) = points(:, 1:3) + velocity * time;

end