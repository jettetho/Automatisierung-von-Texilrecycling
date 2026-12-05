function [acc,a1,a2]=calc_acc(x,v_tcp,a_tcp,kin)
%--------------------------------------------------------------------------
% acc=calc_acc(x,v,a,kin)
% 
% Berechnet Die Beschleunigung an den Antrieben, ausgehend von einer 
% Geschwindigkeit v und einer Beschleunigung a am TCP (kartesisch) 
% 
% verwendet Hessematrix und Jakobimatrix
%
% EINGABE
%   x:      Position, wo ausgewertet wird
%   v:      Verfahrgeschwindigkeit (Richtung)
%   a:      Beschleunigung (Richtung)
%   kin:    Kinematikstruktur fuer Delta
%--------------------------------------------------------------------------

% R. Altenburger 30.8.2007
v_tcp=v_tcp(:);
a_tcp=a_tcp(:);
J=calc_delta_jac(x,kin);
H=calc_delta_hess(x,kin);
a1=zeros(3,1);
for i=1:3;
    a1(i)=v_tcp'*H(:,:,i)*v_tcp;   % Dies berechnet die Zeitableitung der Jakobi
end
a2=J*a_tcp;
acc=a1+a2; % =dJ/dt*v + J*dv/dt
