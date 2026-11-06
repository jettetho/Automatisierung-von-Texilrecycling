% Parametrisiert einen Gelenkwinkelpfad
%
% INPUT:
%    q      Gelenkwinkel mit Shape (m, N).
%                m = Anzahl der Gelenke
%                N = Anzahl der Pfadpunkte
%
% OUTPUT:
%   Path    Struktur mit:
%                q:      Gelenkwinkel, Shape (m, N)
%                s:      Bogenlänge, Shape (N,)
%                ds:     Bogenlängendifferenzen, Shape (N-1,)
%                dqds:   Erste Ableitung dq/ds, Shape (m, N)
%                d2qds2: Zweite Ableitung d²q/ds², Shape (m, N)

function path = parameterizePath(q)

    % q : m x N Gelenkwinkel
    [m, N] = size(q);

    % Bogenlängendifferenzen berechnen
    ds = zeros(1, N-1);

    for i = 1: N-1
        ds(i) = norm(q(:, i+1) - q(:, i));
    end

    % gesamte Bogenlänge
    s = [0, cumsum(ds)];

    % Erste Ableitung dq/ds
    dqds = zeros(m, N);

    for j = 1:m
        dqds(j,:) = gradient(q(j,:), s);
    end

    % Zweite Ableitung d²q/ds²
    d2qds2 = zeros(m, N);

    for j = 1:m
        d2qds2(j,:) = gradient(dqds(j,:), s);
    end

    % Struktur
    path.q = q;
    path.s = s;
    path.ds = ds;
    path.dqds = dqds;
    path.d2qds2 = d2qds2;
    
end
