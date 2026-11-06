% Funktion, welche Gleitkommazufallszahlen als Spaltenvektor zwischen 2 Grenzen erzeugt
%
% INPUT:
%   ulim    untere Grenze
%   olim    obere Grenze
%   N       Anzahl
%
% OUTPUT:
%   v       Spaltenvektor

function v = zufallszahl(ulim, olim, N)
    
    v = ulim + (olim - ulim) * rand(N,1);

end