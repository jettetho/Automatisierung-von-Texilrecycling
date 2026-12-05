function h=draw_delta(kin,x)
%--------------------------------------------------------------------------
% h=draw_delta(kin,x)
%
%ODER
%
% h=draw_delta(kin)
%
% Zeichnet vereinfachte Delta Kinematik, wenn keine Posit. uebergeben 
% wird, so wird in der Mittelstellung dargestellt
%
% EINGABE
%   kin:    Kinematikstruktur fier Delta
%   x:      Position, wo gezeichnet wird
%--------------------------------------------------------------------------

% R. Altenburger 20.07.2007
clf
mm2m=.001;
if ~isfield(kin,'Platf') && nargin ==1
    [a,kin]=tr_delta_x2ax([0 0 0],kin);
end
if nargin ==2
    [a,kin]=tr_delta_x2ax(x,kin);
end
%%%%%%%%%%%%%%%%%%%%%%%%%%
P=kin.Platf;
h(1)=patch(P(1,:),P(2,:),P(3,:),1,'Facecolor','r');
B=(kin.B0(:,1:2:5)+kin.B0(:,2:2:6))/2;
B=B(:,[1 1 2 2 3 3]);
G=kin.B_Gel;
for k=1:2:5
    h(1+(k+1)/2)=patch([B(1,k) G(1,(0:1)+k)],[B(2,k) G(2,(0:1)+k)],[B(3,k) G(3,(0:1)+k)],1,'Facecolor','k');
end
for k=1:6
    h(k+4)=line([P(1,k) G(1,k)],[P(2,k) G(2,k)],[P(3,k) G(3,k)]);
    set(h,'Linewidth',3)
end
view(12,2);
axis equal
%axis([-194.6836  134.5299 -193.0125  193.0125 -120.0000    6.6644])
%axis([-160.6836  170.5299 -160.0125  160.0125 -150.0000    120.6644])
drawnow
if ~nargout
    clear h
end