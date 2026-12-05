function [ph,kin]=tr_delta_x2ax(x,kin,emb)
%--------------------------------------------------------------------------
% [ph,kin]=tr_delta_x2ax(x,kin)
%
% Berechnet Ruecktrafo (TCP-Koordinaten zu Motorwinkel)
%
% EINGABE
%   x:      Position, wo ausgewertet wird (mm)
%   kin:    Kinematikstruktur fuer Delta
% AUSGABE
%   ph:     Winkel der Antriebe (rad)
%   kin:    transformierte Kinematik
%--------------------------------------------------------------------------

% R. Altenburger 9.7.2007
x=x(:);
if nargin<3
    emb = 0;
end
P0=kin.P0+x;   % Verschiebe Grundplattform um x
ph = zeros(5,1);
for k=1:2:5                   % Gehe ueber Arme
    R = kin.L1(k);             % Radien der Hauptarme
    A = calcrot_z(kin.TH_AX(k));% Rotation nach unten
    Pr = A'*P0(:,k);          % Dies ist die nach unten gedrehte Plattform
    Br1 = A'*kin.B0(:,k);     
    delta = atan2(Br1(1)-Pr(1),Br1(3)-Pr(3));
    L2_eff = sqrt(kin.L2(k)^2-(Pr(2)-Br1(2))^2);
    b = Pr-Br1;b(2)=0;
    b_=norm(b);
    gam = acos((kin.L1(k)^2+b_^2-L2_eff^2)/(2*kin.L1(k)*b_));%Kosinussatz
    ph(k) = -(pi/2-(gam-delta));
    if nargout>1 && ~emb             %% Wenn Kinematik zurückgeben werden soll
        Br2=A'*kin.B0(:,k+1);
        B1=Br1+[kin.L1(k)*cos(ph(k));0;kin.L1(k)*sin(ph(k))];
        B2=Br2+[kin.L1(k)*cos(ph(k));0;kin.L1(k)*sin(ph(k))];
        kin.B_Gel(:,k)=A*B1;
        kin.B_Gel(:,k+1)=A*B2;
        kin.Platf = P0;
        n0 = kin.Platf(:,k)-kin.B_Gel(:,k);
        if ~isreal(n0)
            3;
        end
        A=n2A(n0);
        kin.A_Stb(:,:,k)=A;
        kin.A_Stb(:,:,k+3)=A;
        kin.PH=ph;
        kin.PCM=x;
    end
end
ph=ph(1:2:5);
ph=ph(:);      % Vorzdreher dann, analog Steuerung
%kin.Stb_CG=.5*(kin.Platf+kin.B_Gel);