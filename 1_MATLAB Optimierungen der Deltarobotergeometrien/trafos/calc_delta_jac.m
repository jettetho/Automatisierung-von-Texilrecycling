function J=calc_delta_jac(x,kin)
%--------------------------------------------------------------------------
% J=calc_delta_jac(x,kin)
% 
% Berechnet numerisch die Jakobimatrix der Ruecktrafo
% verwendet zentrierte Differenzen.
%
% EINGABE
%   x:      Position, wo ausgewertet wird
%   kin:    Kinematikstruktur fier Delta
%--------------------------------------------------------------------------

% R. Altenburger 9.7.2007
x=x(:);
dx=1E-6;
J=zeros(3);
for k=1:3
    DX=zeros(3,1);
    DX(k)=dx;
    ob=tr_delta_x2ax(x+DX,kin);
    un=tr_delta_x2ax(x-DX,kin);
    J(:,k)=(ob-un)/(2*dx);
end
return
if ~isreal(J)
    disp('ACHTUNG IMAGINAERANTEILE IN JAKOBIMATRIX!!!');
end
