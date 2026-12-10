% Funktion, welche aus einem oder zwei Pick- und einem Place-Punkt weitere Positionen ((Home, Prepick), Pickend, Postpick-Preplace, Placeend, Postplace, (Prepick2, Pick2) / (Home)) für Spline erzeugt
% Standzeit (Förderbanderkennung) (vorher = 0.3, nachher = 0.5, kein Förderband = 0.0)
%
% INPUT:
%   pick                aktuelle Pickposition (x, y, z, drehachse) (pickVorher ist dieselbe Position, wenn übergeben)
%   place               aktuelle Placeposition (x, y, z, drehachse)
%   vBand               Geschwindigkeit Förderband (vx, vy, vz)
%   dt                  Zeit, zwischen Pick und Pickend / Place und Placeend
%   roboter             Nummer des Roboters, für welchen die Punkte berechnet werden sollten
%   pickVorher (opt)    vorherige übergebene Pickposition (x, y, z, drehachse) falls Zyklusberechnung von aktuellem Pickpunkt und nicht von Homeposition starten soll
%   pickNachher (opt)   nächste Pickposition (x, y, z, drehachse) falls Zyklusberechnung bis nächsten Pickpunkt und nicht bis Homeposition gehen soll
%
% OUTPUT:
%   pos             Positionen (Spalten: [X Y Z C Standzeit vx vy vz])

function pos = positions(pick, place, vBandPick, vBandPlace, dt, roboter, options)

    % Argumente mit Options für pickVorher und pickNachher, da Übergabe optional
    arguments
        pick
        place
        vBandPick
        vBandPlace
        dt
        roboter
        options.pickVorher = []
        options.pickNachher = []
    end

    % Optionale Parameter aus Struktur holen
    pickVorher = options.pickVorher;
    pickNachher = options.pickNachher;

    
    % Roboter 2 und 4 sind um 180° gedreht
    if roboter == 2 || roboter == 4
        bandSign = -1;
    else
        bandSign = 1;
    end


    % Home- & Endposition (evtl. leicht nach unten verschieben
    homeposition = [0.0, 0, 0.03, 0, 0, 0, 0, 0];
    
    if roboter == 2 || roboter == 4
        endposition = [0.0, 0.0, 0.03, 0, 0, 0, 0, 0];
    else   
        endposition = [0.0, -0.0, 0.03, 0, 0, 0, 0, 0];
    end

    % Pickposition komplett erstellen
    pickposition = zeros(1, 8);
    pickposition(1:4) = pick;
    pickposition(5) = 0.3;
    pickposition(6:8) = vBandPick;

    % Pickendposition komplett erstellen (Verschiebung in Förderbandrichtung und Förderbandende ändern)
    pickendposition = pickposition;
    pickendposition(1:3) = pick(1:3) + bandSign * vBandPick * dt;
    pickendposition(5) = 0.5;


    % Placeposition komplett erstellen
    placeposition = zeros(1, 8);
    placeposition(1:4) = place;
    placeposition(5) = 0.3;
    placeposition(6:8) = vBandPlace;

    % Placeendposition komplett erstellen (Verschiebung in Förderbandrichtung und Förderbandende ändern)
    placeendposition = placeposition;
    placeendposition(1:3) = place(1:3) + bandSign * vBandPlace * dt;
    placeendposition(5) = 0.5;


    % NextPickposition komplett erstellen
    if ~isempty(pickNachher)
        nextPickposition = zeros(1, 8);
        nextPickposition(1:4) = pickNachher;
        nextPickposition(5) = 0.3;
        nextPickposition(6:8) = vBandPick;
    end


    % Richtung bestimmen Home -> Pick (Einheitsvektor)
    dirPick = einheitsvektor(pickposition(1:3) - homeposition(1:3));
    
    % Richtung bestimmen Pickend -> Place (Einheitsvektor)
    dirTransport = einheitsvektor(placeposition(1:3) - pickendposition(1:3));

    % Richtung bestimmen Placeend -> nächster Pick
    if ~isempty(pickNachher)
        dirNextPick = einheitsvektor(pickNachher(1:3) - placeendposition(1:3));
    end
    
    % Richtung bestimmen Placeend -> Home (Einheitsvektor)
    dirPlace = einheitsvektor(endposition(1:3) - placeendposition(1:3));

    % Pickförderbandrichtung (Einheitsvektor)
    dirBandPick = einheitsvektor(bandSign * vBandPick);

    % Placeförderbandrichtung (Einheitsvektor)
    dirBandPlace = einheitsvektor(bandSign * vBandPlace);


    if isempty(pickVorher) && ~isempty(pickNachher)
        % Positionen von Home, bis nächsten Pick (pickNacher) (nicht zu Home) berechnen
        % Positionsarray erzeugen (Home->Prepick->Pick->Pickend->Postpick-Preplace->Place->Placeend->Postplace->PrepickNachher->PickNachher)
        pos = nan(11, 8);

        % Standzeiten = 0.0 für kein Förderband definieren
        pos(:, 5) = 0.0;

        % Anfangsposition = Homeposition
        pos(1, :) = homeposition;

        % Positionen Pick, Pickend, Place, Placeend und PickNachher definieren
        pos(3, :) = pickposition;
        pos(4, :) = pickendposition;
        pos(7, :) = placeposition;
        pos(8, :) = placeendposition;
        pos(end, :) = nextPickposition;


        % Pre- und Postpunkte bestimmen
        % Prepick (25mm in Richtung vor Pick und ein wenig in Förderbandrichtung, 5mm in z-Richtung)
        pos(2, 1:2) = pickposition(1:2) - 0.023 * (0.95 * dirPick(1:2) + 0.05 * dirBandPick(1:2));
        pos(2, 3) = pickposition(3) + 0.00425;

        % Postpick und Preplace (Punkte zwischen Pickend und Place)
        pos(5, 1:2) = pickendposition(1:2) + 0.023 * (0.95* dirTransport(1:2) + 0.05 * dirBandPick(1:2));
        pos(5, 3) = pickendposition(3) + 0.0035;

        pos(6, 1:2) = placeposition(1:2) - 0.023 * (0.95* dirTransport(1:2) + 0.05 * dirBandPlace(1:2));
        pos(6, 3) = placeposition(3) + 0.0035;

        % Postplace (25mm in Richtung nach Place und ein wenig in Förderbandrichtung, 5mm in z-Richtung)
        pos(end-2, 1:2) = placeendposition(1:2) + 0.023 * (0.95 * dirNextPick(1:2) + 0.05 * dirBandPlace(1:2));
        pos(end-2, 3) = placeendposition(3) + 0.00425;

        % PrepickNachher (25mm in Richtung nächstem Pick und ein wenig in Förderbandrichtung, 5mm in z-Richtung)
        pos(end-1, 1:2) = nextPickposition(1:2) - 0.023 * (0.95 * dirNextPick(1:2) + 0.05 * dirBandPick(1:2));
        pos(end-1, 3) = nextPickposition(3) + 0.00425;


    elseif ~isempty(pickVorher) && ~isempty(pickNachher)
        % Positionen von Pick (nicht von Home), bis nächsten Pick (pickNachher) berechnen
        % Positionsarray erzeugen (Pick->Pickend->Postpick-Preplace->Place->Placeend->Postplace->PrepickNachher->PickNachher)
        pos = nan(9, 8);

        % Standzeiten = 0.0 für kein Förderband definieren
        pos(:, 5) = 0.0;

        % Positionen Pick, Pickend, Place, Placeend und PickNachher definieren
        pos(1, :) = pickposition;
        pos(2, :) = pickendposition;
        pos(5, :) = placeposition;
        pos(6, :) = placeendposition;
        pos(end, :) = nextPickposition;


        % Pre- und Postpunkte bestimmen
        % Postpick und Preplace (Punkte zwischen Pickend und Place)
        pos(3, 1:2) = pickendposition(1:2) + 0.023 * (0.95* dirTransport(1:2) + 0.05 * dirBandPick(1:2));
        pos(3, 3) = pickendposition(3) + 0.0035;

        pos(4, 1:2) = placeposition(1:2) - 0.023 * (0.95* dirTransport(1:2) + 0.05 * dirBandPlace(1:2));
        pos(4, 3) = placeposition(3) + 0.0035;

        % Postplace (25mm in Richtung nach Place und ein wenig in Förderbandrichtung, 5mm in z-Richtung)
        pos(end-2, 1:2) = placeendposition(1:2) + 0.023 * (0.95 * dirNextPick(1:2) + 0.05 * dirBandPlace(1:2));
        pos(end-2, 3) = placeendposition(3) + 0.00425;    

        % PrepickNachher (25mm in Richtung nächstem Pick und ein wenig in Förderbandrichtung, 5mm in z-Richtung)
        pos(end-1, 1:2) = nextPickposition(1:2) - 0.023 * (0.95 * dirNextPick(1:2) + 0.05 * dirBandPick(1:2));
        pos(end-1, 3) = nextPickposition(3) + 0.00425;  


    elseif ~isempty(pickVorher) && isempty(pickNachher)
        % Positionen von Pick (nicht von Home), aber bis Home berechnen
        % Positionsarray erzeugen (Pick->Pickend->Postpick-Preplace->Place->Placeend->Postplace->Home)
        pos = nan(8, 8);

        % Standzeiten = 0.0 für kein Förderband definieren
        pos(:, 5) = 0.0;

        % Positionen Pick, Pickend, Place, Placeend und Home definieren
        pos(1, :) = pickposition;
        pos(2, :) = pickendposition;
        pos(5, :) = placeposition;
        pos(6, :) = placeendposition;
        pos(end, :) = endposition;


        % Pre- und Postpunkte bestimmen
        % Postpick und Preplace (Punkte zwischen Pickend und Place)
        pos(3, 1:2) = pickendposition(1:2) + 0.023 * (0.95* dirTransport(1:2) + 0.05 * dirBandPick(1:2));
        pos(3, 3) = pickendposition(3) + 0.0035;

        pos(4, 1:2) = placeposition(1:2) - 0.023 * (0.95* dirTransport(1:2) + 0.05 * dirBandPlace(1:2));
        pos(4, 3) = placeposition(3) + 0.0035;

        % Postplace (25mm in Richtung nach Place und ein wenig in Förderbandrichtung, 5mm in z-Richtung)
        pos(end-1, 1:2) = placeendposition(1:2) + 0.023 * (0.95 * dirPlace(1:2) + 0.05 * dirBandPlace(1:2));
        pos(end-1, 3) = placeendposition(3) + 0.00425;


    else
        % Positionen von Home zu Home berechnen
        % Positionsarray erzeugen (Home->Prepick->Pick->Pickend->Postpick-Preplace->Place->Placeend->Postplace->Home)
        pos = nan(10, 8);

        % Standzeiten = 0.0 für kein Förderband definieren
        pos(:, 5) = 0.0;

        % Anfangs- und Endposition = Homeposition
        pos(1, :) = homeposition;
        pos(end, :) = endposition;

        % Positionen Pick, Pickend, Place, Placeend definieren
        pos(3, :) = pickposition;
        pos(4, :) = pickendposition;
        pos(7, :) = placeposition;
        pos(8, :) = placeendposition;


        % Pre- und Postpunkte bestimmen
        % Prepick (25mm in Richtung vor Pick und ein wenig in Förderbandrichtung, 5mm in z-Richtung)
        pos(2, 1:2) = pickposition(1:2) - 0.023 * (0.95 * dirPick(1:2) + 0.05 * dirBandPick(1:2));
        pos(2, 3) = pickposition(3) + 0.00425;

        % Postpick und Preplace (Punkte zwischen Pickend und Place)
        pos(5, 1:2) = pickendposition(1:2) + 0.023 * (0.95* dirTransport(1:2) + 0.05 * dirBandPick(1:2));
        pos(5, 3) = pickendposition(3) + 0.0035;

        pos(6, 1:2) = placeposition(1:2) - 0.023 * (0.95* dirTransport(1:2) + 0.05 * dirBandPlace(1:2));
        pos(6, 3) = placeposition(3) + 0.0035;

        % Postplace (25mm in Richtung nach Place und ein wenig in Förderbandrichtung, 5mm in z-Richtung)
        pos(end-1, 1:2) = placeendposition(1:2) + 0.023 * (0.95 * dirPlace(1:2) + 0.05 * dirBandPlace(1:2)); 
        pos(end-1, 3) = placeendposition(3) + 0.00425;
    end

    % Drehwinkel kontinuierlich machen, damit keine Sprünge entstehen
    % Drehwinkel kontinuierlich machen, NaN ignorieren
    rot = pos(:, 4);

    valid = ~isnan(rot);

    rotValid = deg2rad(rot(valid));
    rotValid = unwrap(rotValid);
    rotValid = rad2deg(rotValid);

    pos(valid, 4) = rotValid;

end

