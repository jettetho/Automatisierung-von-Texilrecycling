% Funktion, welcher einen Einheitsvektor macht
%
% INPUT:
%   v   Vektor
%
% OUTPUT:
%   v   Einheitsvektor

function v = einheitsvektor(v)
    
    % Vektornorm berechnen
    n = norm(v);

    % Überprüfen ob > 0
    if n > 0
        v = v / n;
    end
end