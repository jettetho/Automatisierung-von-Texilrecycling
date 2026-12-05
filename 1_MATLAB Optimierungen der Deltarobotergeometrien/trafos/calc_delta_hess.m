function H=calc_delta_hess(x,kin);
%--------------------------------------------------------------------------
% H=calc_delta_hess(x,kin)
% 
% Berechnet numerisch die Hessematrix der Ruecktrafo
% verwendet zentrierte Differenzen.
% H ist Tensor 3. Stufe, Index 1,2 geht ueber xyz, Index 3 ueber Antriebe
%
% EINGABE
%   x:      Position, wo ausgewertet wird
%   kin:    Kinematikstruktur fier Delta
%--------------------------------------------------------------------------

% R. Altenburger 30.8.2007
x=x(:);
N=3;
dx=1e-5;
H=zeros(N,N,N);% dritter Index ueber die Antriebe, 1,2 ueber xyz
% Diagonaleintraege
for j=1:N   % berechne d2f/dxdx n(Diagonale der Hesse)
    DX=zeros(3,1);DX(j)=dx;
    ob=tr_delta_x2ax(x+2*DX,kin);
    un=tr_delta_x2ax(x-2*DX,kin);
    mi=tr_delta_x2ax(x,kin);
    H(j,j,:)=(ob-2*mi+un)/(4*dx^2);
end
% dxdy    
DX=zeros(3,1);DX(1)=dx;
DY=zeros(3,1);DY(2)=dx;
w1=tr_delta_x2ax(x+DX+DY,kin);
w2=tr_delta_x2ax(x+DX-DY,kin);
w3=tr_delta_x2ax(x-DX+DY,kin);
w4=tr_delta_x2ax(x-DX-DY,kin);
% f(x+d,y+d,z)-f(x+d,y-d,z)-f(x-d,y+d,z)+f(x-d,y-d,z)
H(1,2,:)=(w1-w2-w3+w4)/(4*dx^2);
H(2,1,:)=H(1,2,:);
% dxdz    
DX=zeros(3,1);DX(1)=dx;
DZ=zeros(3,1);DZ(3)=dx;
w1=tr_delta_x2ax(x+DX+DZ,kin);
w2=tr_delta_x2ax(x+DX-DZ,kin);
w3=tr_delta_x2ax(x-DX+DZ,kin);
w4=tr_delta_x2ax(x-DX-DZ,kin);
H(1,3,:)=(w1-w2-w3+w4)/(4*dx^2);
H(3,1,:)=H(1,3,:);
% dydz    
DY=zeros(3,1);DY(2)=dx;
DZ=zeros(3,1);DZ(3)=dx;
w1=tr_delta_x2ax(x+DY+DZ,kin);
w2=tr_delta_x2ax(x+DY-DZ,kin);
w3=tr_delta_x2ax(x-DY+DZ,kin);
w4=tr_delta_x2ax(x-DY-DZ,kin);
H(2,3,:)=(w1-w2-w3+w4)/(4*dx^2);
H(3,2,:)=H(2,3,:);

            