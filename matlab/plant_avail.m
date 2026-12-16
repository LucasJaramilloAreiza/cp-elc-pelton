function Pe = plant_avail(p, qs)
if nargin < 2, qs = p.q_scale; end
Pm = plant_torque(p, p.wn, qs)*p.wn;
a = p.Ra/p.Sb; c = p.P0 - Pm;
Pe = (-1 + sqrt(1 - 4*a*c))/(2*a);
end
