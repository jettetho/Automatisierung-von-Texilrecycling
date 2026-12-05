function A=n2A(n,roll)
% 
% A=n2A(n,roll) ODER
%
% A=n2A(n)      (roll=0;)
% 
% gibt Rotationsmatrix zurück, die den vektor nz=[0 0 1]' auf n
% zurueckdreht



if nargin==1
    roll=0;
end
n=n/norm(n);
TH=-atan2(n(3),sqrt(n(2)^2+n(1)^2))+pi/2;
PH=atan2(n(2),n(1));
A=calcrot_z(PH)*calcrot_y(TH)*calcrot_z(roll);