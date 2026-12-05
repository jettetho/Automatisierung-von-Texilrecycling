function [c,the,phi]=calc_isosurf(func,x0,kin,nom);
% zb mit [s,t,p]=calc_isosurf('calc_cond',[0 0 -80]',kin,3);
N=24;
phi=linspace(-pi,pi,N);
the=linspace(0.5,pi-.5,N);
alt=50;
for i=1:length(phi);
    for j=1:length(the);
        r3=[sin(the(j))*cos(phi(i)) sin(the(j))*sin(phi(i)) cos(the(j))]';%r=r/norm(r);%Richtungsvektor der Fahrt
        f=fzero(func,alt,[],x0,r3,kin,nom);%w=feval(func,varargin{1}+R*r3,varargin{2});
        if f<0
            f=fzero(func,-f,[],x0,r3,kin,nom);%w=feval(func,varargin{1}+R*r3,varargin{2});
        end 
        if f<0
            f=fzero(func,112,[],x0,r3,kin,nom);%w=feval(func,varargin{1}+R*r3,varargin{2});
        end
%        [a,b]=tr_delta_x2ax(x0+f*r3,kin);        draw_delta(b)        pause
        c(i,j)=f;
        if isnan(f);
            alt=50;
        else
            alt=f;
        end
            
    end
end
plotorbit(the,phi,c);