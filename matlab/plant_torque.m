function T = plant_torque(p, w_g, qs)
% Pelton torque reflected to the generator shaft [N m]
if nargin < 3, qs = p.q_scale; end
wt = w_g/p.N; r = p.D/2;
Tt = p.rho*p.Q*qs*r*(p.vj - wt*r)*(1 + p.k) - p.b*wt;
T = p.eta_b*max(Tt, -50)/p.N;
end
