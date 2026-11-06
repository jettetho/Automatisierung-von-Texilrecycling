% Erzeugt aus der zeitoptimierten Trajektorie eine Trajektorie mit konstantem dt
% (für eine spätere Ansteuerung ist ein konstantes dt sinnvoll)
%
% INPUT:
%   qt            Gelenkwinkel
%   qdt           Gelenkgeschwindigkeit
%   qddt          Gelenkbeschleunigung
%   tt            Zeit
%
% OUTPUT:
%   qtUniform      Gelenkwinkel
%   qdtUniform     Gelenkgeschwindigkeit
%   qddtUniform    Gelenkbeschleunigung
%   ttUniform      Zeit

function [qtUniform, qdtUniform, qddtUniform, ttUniform] = resampleTrajectory(qt, qdt, qddt, tt)

    % Auflösung 1 ms (1kHz) (sollte gleich sein, wie die Robotersteuerfrequenz)
    dtOut = 0.001;  % 1 ms

    % Endzeit auf nächstes Raster aufrunden
    tEnd = ceil(tt(end) / dtOut) * dtOut;

    % Zeitskala mit einheitlichem dt erzeugen (letzter Zeitwert ist enthalten)
    ttUniform = tt(1):dtOut:tEnd;
    

    qtUniform = zeros(size(qt, 1), length(ttUniform));
    qdtUniform = zeros(size(qtUniform));
    qddtUniform = zeros(size(qtUniform));

    % Trajektorie auf einheitliche Abstände interpolieren
    for j = 1:size(qt, 1)

        % Nur innerhalb des ursprünglichen Zeitbereichs interpolieren
        idx = ttUniform <= tt(end);

        qtUniform(j, idx) = interp1(tt, qt(j, :), ttUniform(idx));
        qdtUniform(j, idx) = interp1(tt, qdt(j, :), ttUniform(idx));
        qddtUniform(j, idx) = interp1(tt, qddt(j, :), ttUniform(idx));

        % Falls das neue Raster über das ursprüngliche Ende hinausgeht: letzten Wert halten
        idxEnd = ttUniform > tt(end);

        qtUniform(j, idxEnd) = qt(j, end);
        qdtUniform(j, idxEnd) = qdt(j, end);
        qddtUniform(j, idxEnd) = qddt(j, end);
    end

end