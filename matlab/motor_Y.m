function Y = motor_Y(p, P, pf, start, kst, pfst)
% Single-phase induction motor admittance [pu]; start = locked rotor
if ~start
  Y = (P/p.Sb)*(1 - 1i*tan(acos(pf)));
else
  Ist = kst*(P/(p.Vn*pf))/p.In;
  Y = Ist*(pfst - 1i*sqrt(1 - pfst^2));
end
end
