% Funktion, welche die Pick1 und Pick2 Punkte nach der ähnlichsten Position sortiert
%% wird nicht mehr benötigt
% Kann noch optimiert werden!!!
%
% INPUT:
%   pick1       Pick2 Punkte (Nx4)
%   pick2       Pick2 Punkte (Nx4)
%
% OUTPUT:
%   pick1sort   sortierte Pick1 Punkte (Nx4)
%   pick2sort   sortierte Pick2 Punkte (Nx4)

function [pick1sort, pick2sort] = sortPick(pick1, pick2)

    N = size(pick1, 1);

    % Distanzmatrix zwischen allen Punkten
    dist = zeros(N, N);


    for i = 1:N
        for j = 1:N

            % X- und Y- Differenz
            dx = pick1(i,1) - pick2(j,1);
            dy = pick1(i,2) - pick2(j,2);

            % Gewichte
            gewichtX = 23;
            gewichtY = 19;

            % euklidische Distanz
            dist(i,j) = sqrt((gewichtX * dx)^2 + (gewichtY * dy)^2);

        end
    end

    % optimale Zuordnung
    % Jeder Punkt aus pick1 wird genau einem Punkt aus pick2 zugeordnet
    [pairs, ~] = matchpairs(dist, 1e8);

    % sortierte Arrays erstellen
    pick1sort = zeros(N, size(pick1,2));
    pick2sort = zeros(N, size(pick2,2));

    for k = 1:N

        pick1Index = pairs(k,1);
        pick2Index = pairs(k,2);

        pick1sort(k,:) = pick1(pick1Index,:);
        pick2sort(k,:) = pick2(pick2Index,:);

    end
    

    % Mittelwerte der zugeordneten Punkte
    xSort = (pick1sort(:,1) + pick2sort(:,1)) / 2;
    ySort = (pick1sort(:,2) + pick2sort(:,2)) / 2;

    % X von - zu + & Y von + zu -
    sortData = [xSort, ySort];

    [~, sortIndex] = sortrows(sortData, [1 2], {'ascend', 'descend',});

    pick1sort = pick1sort(sortIndex,:);
    pick2sort = pick2sort(sortIndex,:);

end
