
p0 = [83, 37, 141, 234, 180]; % Startwerte

bounds.lb = [80, 30, 10, 100, 80];  % Min-Werte [R_basis, R_effektor, L1, L2, dz]
bounds.ub = [95, 60, 150, 500, 500]; % Max-Werte

% p0(3) = 260 - p0(1); % Das l2 
% p0(4) = p0(3) * 2; % Das l2 mit 2x l1 startet
% p0(5) = sqrt((p0(3)^2+p0(4)^2)-(p0(1)-p0(2)^2)); % Das Gamma rechtwincklig startet

% options = optimset('Display', 'iter', 'MaxIter', 500);
% [p_opt, fval] = fminsearch(@(p) scan_ws_opt(p, bounds), p0, options);
% 
% % % aktuellt umgewandelt
% fval = 1.032276; % ca.
% p_opt = [85, 40, 154, 235, 184];

% % % max: l1 175mm r_basis 200 gewichtet
% fval = 3.75; % ca.
% p_opt = [97.264879, 56.132592, 174.999999, 275.332796, 200.38];

% % % max: 
% fval = 1.245966; % ca.
% p_opt = [84, 44, 140, 234, 180];

% % max: aktuell
% fval = 1.151832; % ca.
% p_opt = [83, 37, 141, 234, 180];

% % max: aktuell
fval = 1.151832; % ca.
p_opt = [83, 30, 141, 235, 180];

% % % sum: aktuell
% fval = 1.151832; % ca.
% p_opt = [80, 31, 144, 237, 156];

% fval = 3.75; % ca.
% p_opt = [100, 60, 175, 256, 283];


fprintf('Basisradius: %f mm\n', p_opt(1));
fprintf('Effektorradius: %f mm\n', p_opt(2));
fprintf('Oberarmlänge L1: %f mm\n', p_opt(3));
fprintf('Unterarmlänge L2: %f mm\n', p_opt(4));
fprintf('Höhe: %6.2f mm\n', p_opt(5));
gamma = acosd((p_opt(3)^2 + p_opt(4)^2 - ((p_opt(1)-p_opt(2))^2 + p_opt(5)^2)) / (2*p_opt(3)*p_opt(4)));
fprintf('Gamma: %6.2f Grad\n', gamma);
% fprintf('Minimale Kondizionszahl: %f\n', fval);
fprintf('gewichtete minimale Kondizionszahl: %f\n', fval);

ini_delta_gross(p_opt);