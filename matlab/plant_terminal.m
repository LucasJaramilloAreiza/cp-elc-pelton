function [V, I] = plant_terminal(p, f, Y, I, iters)
% Terminal voltage/current [pu] of the harmonic-excited alternator feeding admittance Y [pu]
if nargin < 5, iters = 2; end
Z = p.Ra + 1i*p.Xs*f/p.fn;
den = abs(1 + Z*Y); aY = abs(Y);
for n = 1:iters
  E = min(p.Emax, (1 + p.kappa*I)*(max(f,1)/p.fn)^p.beta);
  V = E/den; I = V*aY;
end
end
