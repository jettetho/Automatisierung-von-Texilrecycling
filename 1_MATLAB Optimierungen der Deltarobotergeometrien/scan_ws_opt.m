function r = scan_ws_opt(p, bounds)
addpath ./trafos/
if any(p < bounds.lb) || any(p > bounds.ub)
    r = 1e10;
    return;
end
if (p(1) + p(3)) > 224
    r = 1e10;
    return;
end
kin = ini_delta_opt(p);
if ~isreal(kin.B0) || any(isnan(kin.B0(:)))
    r = 1e10;
    return;
end
N=20;
clf
XM=.35/2;YM=.28/2;ZM=.005;
Z0=0;
X=linspace(-XM,XM,N);
Y=linspace(-YM,YM,N);
Z=linspace(Z0-ZM,Z0+ZM,N);
c=zeros(N,N,N);
typ='cond';
for i=1:N
    for j=1:N
        for k=1:N
            switch typ
                case 'cond'
                    J=calc_delta_jac([X(i) Y(j) Z(k)],kin);
                    c(j,i,k)=cond(J);
                case 'maxs'
                    J=calc_delta_jac([X(i) Y(j) Z(k)],kin);
                    r=1e4*max(eig(J'*J));
                    c(i,j,k)=r;
                case 'besc'
                    [r,r1,r2]=calc_acc([X(i) Y(j) Z(k)],[1 0 0],[20 0 0],kinsm);
                    c(i,j)=max(abs(r));                    
                    c1(i,j)=max(abs(r1));                    
                    c2(i,j)=max(abs(r2));
            end
            
        end
    end
end

% % Maximale Konditionszahl
% r = max(c(:));

% Gewichtete Konditionszahl exponentiel mit dem Abstand zu 0/0
[X_grid, Y_grid, Z_grid] = meshgrid(X, Y, Z);

R_dist = sqrt(X_grid.^2 + Y_grid.^2 + (Z_grid - Z0).^2);
W = exp(-(R_dist.^2) / (2 * (XM / 2)^2));

C_weighted = c .* W;
r = sum(C_weighted(:), 'all');

% % Summe des ganzen Arbeitsbereiches
% r = sum(c, 'all');