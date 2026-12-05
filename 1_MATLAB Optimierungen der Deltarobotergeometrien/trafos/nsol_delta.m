function [sol,erg]= nsol_px(f,x,kin,ax)
% sol= nsol(f,x,kin,ax)
% Levenberg Marquard Löser
% 
evalstr=[f '(x,kin,ax);'];
%
nbinv=0;
maxit=40;
rsham=.5;
n = length(x);
fnrm=1;
itc=0;%iterationszaehler
%
stop_tol=1e-10;
f0= eval(evalstr);
fnrm=norm(f0,inf);
fnrmo=fnrm;
%
dam=1;
% main iteration loop
%
erf=1;
while(fnrm > stop_tol & itc < maxit)
%
%
    rat=fnrm/fnrmo;%fnrm ist maximum des residuums, wenn rat>1 ist das erg. schlechter geworden
    fnrmo=fnrm;
    itc=itc+1;
%
    if(rat > rsham)
%        disp('New J');
        [l, u] =lu(calc_delta_jac(x,kin));
        nbinv=nbinv+1;
    end
%
% compute the step
%
    xold=x;
    tmp = -l\f0;
    step = u\tmp;%L*U=A  :  inv(A)*b=inv(U)*inv(L)*b
    xold=x;
    if fnrm>100
        dam=1-exp(-itc/2);
    else
        dam=1;
    end
    x = x + dam*step;%mache Gaussschritt
    if rat>1 
%           disp('rat>1');
             x = xold+0.2*step;
%sol=x;erg=0;return
    end
    f0= eval(evalstr);
    if ~isreal(f0);
        erf=0;
        break
    end
    fnrm=norm(f0,Inf);
end
if itc==maxit
    erf=0;
end
if isnan(fnrm)
    erf=0;
end
%fprintf('Number of iterations: %d\n',floor(itc));
sol=x;
erg.nbinv=nbinv;
erg.nb_iter=itc;
erg.erf=erf;
%
