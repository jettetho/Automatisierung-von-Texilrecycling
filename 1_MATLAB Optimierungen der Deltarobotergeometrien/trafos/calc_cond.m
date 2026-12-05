function r=calc_cond(sc,x0,rich,kin,nom)
C=cond(calc_delta_jac(x0+sc*rich,kin));
r=C-nom;
