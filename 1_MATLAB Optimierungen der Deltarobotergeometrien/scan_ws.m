addpath ./trafos/
N=30;
NZ=5;
clf
% XM=.45/2;YM=.45/2;ZM=.3;
XM=.35/2;YM=.28/2;ZM=.005;
Z0=0;
X=linspace(-XM,XM,N);
Y=linspace(-YM,YM,N);
Z=linspace(Z0-ZM,Z0+ZM,(NZ));
c=zeros(N,N,NZ);
typ='cond';
for i=1:N
    for j=1:N
        for k=1:NZ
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
%return
[x,y,z] = meshgrid(X,Y,Z);
slice(x,y,z,c,0,0,0)
mi = min(min(min(c)));
ma = max(max(max(c)));
isosurface(x,y,z,c,1.5);
grid on;
colorbar
axis equal
%h2=isosurface(x,y,z,c,mi*1.3);
%set(h2,'Facealpha',.3)


[max_val, idx] = max(c(:));
[i, j, k] = ind2sub(size(c), idx);
x_max = x(idx); 
y_max = y(idx);
z_max = z(idx);

figure(3); clf;

x_vec = x(:);
y_vec = y(:);
z_vec = z(:);
c_vec = c(:);

cond_min = min(c_vec); 
% cond_red = max(c_vec);
cond_red = 7.5;
s = scatter3(x_vec, y_vec, z_vec, 35, c_vec, 'filled');
clim(sort([cond_min, cond_red]));
cmap = jet(256); 
colormap(cmap);
isosurface(x,y,z,c,1.5);
isosurface(x,y,z,c,2);
isosurface(x,y,z,c,3);
hold on;
plot3(x_max, y_max, z_max, 'ko', ... 
      'MarkerSize', 12, ...
      'LineWidth', 2, ...
      'Color', 'black');

text(x_max-0.02, y_max, z_max-0.01, sprintf('  Max: %.2f', max_val), ...
     'Color', 'black', ...
     'FontWeight', 'bold', ...
     'VerticalAlignment', 'top', ...
     'HorizontalAlignment', 'center');
hold off;
colorbar;
t = title('Konditionszahlen im Arbeitsraum für Deltaroboter', 'FontSize', 12, 'FontWeight', 'bold');
t.Units = 'normalized';
t.Position(2) = 1.08;
xlabel('X-Achse');
yl = ylabel('Y-Achse');
yl.Position(2) = yl.Position(2) + 0.1;
zl = zlabel('Z-Achse');
zl.Position(1) = zl.Position(1) + 0.425;
zl.Position(2) = zl.Position(2) - 0.05;
zl.Position(3) = zl.Position(3) - 0.01;
axis equal;
grid on;
box on;
view(3);
