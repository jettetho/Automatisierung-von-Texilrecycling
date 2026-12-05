function f=calc_diff_ax(x,kin,axpos);
% Hilfsfunktion
ax=tr_delta_x2ax(x,kin);
f=ax-axpos;

