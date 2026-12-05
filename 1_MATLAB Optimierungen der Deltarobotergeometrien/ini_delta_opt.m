% Initialisiere Deltaroboter
% 
%            2 +---+ 1
%             /  ^  \
%            /   |x  \
%           / <--o    \
%        3 +  y        + 6
%           +---------+
%           4         5
%
%
function kin = ini_delta_opt(p)
addpath ./trafos/
mm2m=.001;
d2r=pi/180;     % Degree2Radian Umrechnung
% Geometrie der Basis und Plattform über Radien definieren
Rb = p(1) * mm2m;   % Basisradius (Mitte Basis bis Mitte Gelenkpaar)
Rp = p(2) * mm2m;    % Plattformradius / Effektor (Mitte Plattform bis Gelenkpaar)
db = 40 * mm2m;    % Halber Abstand der parallelen Gelenke an der Basis
dp = 40 * mm2m;    % Halber Abstand der parallelen Gelenke an der Plattform
kin.L1 = mm2m * p(3) * ones(1,6); % Oberarm
kin.L2 = mm2m * p(4) * ones(1,6); % Unterarm

kin.TH_AX=[0 0 120 120 240 240]*d2r; % Dies gibt an, wie der jeweilige Arm gegenueber
                            % x=0,y negativ (0 -1 0]' verdreht ist

%PLATTFORM
p0 = [Rp  Rp; 
     -dp  dp; 
       0   0];
A1 = calcrot_z(kin.TH_AX(1));
A2 = calcrot_z(kin.TH_AX(3));
A3 = calcrot_z(kin.TH_AX(5));
kin.P0 = [A1*p0, A2*p0, A3*p0];

% BASISGELENKE
b0 = [Rb  Rb; 
     -db  db; 
       0   0];
% dz = sqrt((p(3)* mm2m)^2 + (p(4)* mm2m)^2 - (Rb - Rp)^2);
dz = p(5) * mm2m;
b0(3,:) = dz;
kin.B0 = [A1*b0, A2*b0, A3*b0];

kin.B_Gel = zeros(3,6);
kin.TCP0  = mm2m * [0 0 0];

% figure(1)
% draw_delta(kin,[0 0 0])
% figure(2)
% scan_ws
% colorbar
