% Generiert aus definierten Positionen einzelne Segmente, wenn die 5. Spalte ungleich 0 ist
%
% INPUT:
%   pos         Positionen N*(8)
%
% OUTPUT:
%   segments    Liste aus Segmenten M* N*(8)

function segments = segments(pos)

    % Liste für die einzelnen Segmente
    segments = {};

    startIdx = 1;
    segmentIdx = 1;

    for i = 1:size(pos,1)

        % Wenn Spalte 5 ungleich 0 ist
        if pos(i, 5) ~= 0

            % Bis einschließlich der Standzeit speichern
            segment = pos(startIdx:i, :);

            % Nur Segmente mit mindestens 2 Punkten hinzufügen
            if size(segment, 1) >= 2
                segments{segmentIdx} = segment;
                segmentIdx = segmentIdx + 1;

            end

            % Neues Segment beginnt ebenfalls mit der Standzeit
            startIdx = i;

        end
    end

    % Falls nach dem letzten Treffer noch Zeilen übrig sind
    if startIdx < size(pos, 1)

        segment = pos(startIdx:end, :);

        % Nur Segment speichern, falls noch mindestens 2 Punkte übrig sind
        if size(segment, 1) >= 2
            segments{segmentIdx} = segment;

        end

    end

end