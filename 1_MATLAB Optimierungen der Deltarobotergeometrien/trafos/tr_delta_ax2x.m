function [tcp,kin,erf]=tr_delta_ax2x(ax,kin,x0)
% tcp = tr_delta_ax2x(Ax,kin,x0)
% ODER:
% tcp = tr_delta_ax2x(Ax,kin)
%
% Berechnet Vorwärtstrafo der Kinematik
% kin:          Kinematikstruktur
% Ax:           Axpositionen
% x0:           Startwert

% Altenburger 15.08.2007
ax=ax(:);
TrafoPars=[1 0 1e-8];
if nargin<3
    x0=[0 0 -.15]';
end

if TrafoPars(1)==1
    [tcp,erf]=nsol_delta('calc_delta_diff_ax',x0,kin,ax);
end
if nargout>1
    [dum,kin]=tr_delta_x2ax(tcp,kin);
end