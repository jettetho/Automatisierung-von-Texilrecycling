% Funktion, welche zufällig N Punkte anordnet und schaut, ob diese
% nicht kollidieren
% pos(:,1) = X-Mittelpunkte
% pos(:,2) = Y-Mittelpunkte
%
% INPUT:
%   N             Anzahl der Stücke
%   laenge        Laenge des Stücks
%   breite        Breite des Stücks
%   xMin/xMax     erlaubter Bereich für die MITTELPUNKTE in x-Richtung
%   yMin/yMax     erlaubter Bereich für die MITTELPUNKTE in y-Richtung
%
% OUTPUT:
%   pos           generierte Positionen

function pos = zufallsPositionen(N, laenge, breite, xMin, xMax, yMin, yMax)

    pos = zeros(N, 2);

    maxVersuche = 10000;

    for i = 1:N

        gefunden = false;

        for versuch = 1:maxVersuche

            % Zufällige Position
            x = zufallszahl(xMin, xMax, 1);
            y = zufallszahl(yMin, yMax, 1);

            if i == 1
                % Erstes Stück kann immer platziert werden
                gefunden = true;
            else
                % Abstand der Mittelpunkte zu allen bisherigen Stücken
                dx = abs(pos(1:i-1, 1) - x);
                dy = abs(pos(1:i-1, 2) - y);

                % Keine Überlappung:
                % Mittelpunktabstand in X >= laenge
                % und/oder Mittelpunktabstand in Y >= breite
                keineKollision = (dx >= laenge) | (dy >= breite);

                gefunden = all(keineKollision);
            end

            if gefunden
                pos(i,:) = [x, y];
                break;
            end
        end

        if ~gefunden
            error(['Es konnte keine kollisionsfreie Position gefunden werden. ', ...
                   'Vergrößere den Bereich oder reduziere N.']);
        end
    end
end