% findet den Zeitpunkt, bei welcher eine definierte Position in der Trajektorie erreicht wird
%
% INPUT:
%   q           Trajektorie
%   t           Zeit
%   defPos      definierte Position karthesisch
%   dimensions  Deltaroboterdimensionen aus deltaroboter.m
%
% OUTPUT:
%   t           Zeit an bestimmtem Index

function t = definedPositiontime(q, t, defPos, dimensions)

    defPosMotor = inverskinematik(defPos(1), defPos(2), defPos(3), dimensions.theta, dimensions);

    % Welche Position entspricht der defPos (kleinster Abstand berechnen)
    dist = vecnorm(q(1:3, :) - defPosMotor, 2, 1);

    [~, idx] = min(dist);

    t = t(idx);

end