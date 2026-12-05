function R=calcrotationmatrix_xyz(ang)
% R=calcrotationmatrix_xyz(ang)
% Berechnet Rotationsmatrix bei Drehung um z um y um x R=Rx*Ry*Rz
%
% korrigierte Winkel in Arbeit von Senol (Vorzeichenfehler bei y)

% Stand 11.11.03
s1=sin(ang(1));s2=sin(ang(2));s3=sin(ang(3));
c1=cos(ang(1));c2=cos(ang(2));c3=cos(ang(3));
R=[c2*c3,-c2*s3,s2;(s1*s2*c3+c1*s3),(-s1*s2*s3+c1*c3),-s1*c2;(-c1*s2*c3+s1*s3),(c1*s2*s3+s1*c3),c1*c2];

