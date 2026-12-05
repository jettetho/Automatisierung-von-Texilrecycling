N=150;
phi=[-pi linspace(-pi+.01,pi,N)];
the=linspace(0.1,pi-.1,N);
alt=50;
x=[0 0 -50]';
J=calc_delta_jac(x,kin);
clear c;
for i=1:length(phi);
    for j=1:length(the);
        r3=[sin(the(j))*cos(phi(i)) sin(the(j))*sin(phi(i)) cos(the(j))]';%r=r/norm(r);%Richtungsvektor der Fahrt
        c(i,j)=max(abs(J*r3));
    end
end
plotorbit(the,phi,c*1e2);