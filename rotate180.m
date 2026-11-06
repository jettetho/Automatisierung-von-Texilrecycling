% Funktion, welche Punkte um 180° in x und y dreht
%
% INPUT:
%   points      Punkte Nx4 [x, y, z, c]
%
% OUTPUT:
%   points      Punkte Nx4 [x, y, z, c]

function points = rotate180(points)
    
    points(:, 1:2) = points(:, 1:2) * (-1);

end