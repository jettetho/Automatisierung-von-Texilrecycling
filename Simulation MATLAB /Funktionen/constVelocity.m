% konstantes Geschwindigkeitsprofil erzeugen
%
% INPUT:
%   q       : Gelenkwinkel
%   sd      : Geschwindigkeit
%
% OUTPUT:
%   qt      : Gelenkwinkel
%   qdt     : Gelenkgeschwindigkeit
%   qddt    : Gelenkbeschleunigung
%   tt      : Zeit

function [qt, qdt, qddt, tt] = constVelocity(q, sd)

    % Bahnparameterisierung
    path = parameterizePath(q);

    s = path.s;

    % Zeit aus konstanter Geschwindigkeit
    dt = diff(s) / sd;

    tt = [0, cumsum(dt)];

    % Position
    qt = q;

    % Geschwindigkeit
    qdt = zeros(size(q));

    for j = 1:size(q,1)
        qdt(j, :) = path.dqds(j, :) * sd;
    end

    % Beschleunigung
    qddt = zeros(size(q));

end
