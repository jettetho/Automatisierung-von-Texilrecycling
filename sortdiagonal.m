% Funktion, welche Punkte der Diagonale entlang (-X zu +X und +Y zu -Y) sortiert
%
% INPUT:
%   points      Punkte [X, y] (N x min2)
%
% OUTPUT:
%   sortpoints  Punkte nach Diagonale sortiert (N x min2)

function sortpoints = sortdiagonal(points)

    x = points(:, 1);
    y = points(:, 2);

    xNorm = (x - min(x)) ./ (max(x) - min(x));
    yNorm = (y - min(y)) ./ (max(y) - min(y));

%    [~, idx] = sort(points(:,1) + points(:,2));
    [~, idx] = sort(xNorm + 2 * yNorm);

    sortpoints = points(idx,:);

end