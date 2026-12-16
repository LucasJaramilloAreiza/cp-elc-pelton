function [code, s] = pi_step(s, p, fm, Ts)
% PI frequency loop + sigma-delta quantization to the 5-stage binary dump bank
Kp = 1200; Ki = 2400; fref = 60;
e = fm - fref; u = Kp*e + s.integ;
if (u > 0 && u < p.Pdmax) || (u >= p.Pdmax && e < 0) || (u <= 0 && e > 0)
  s.integ = s.integ + Ki*e*Ts;
end
u = min(max(u, 0), p.Pdmax);
if isfield(s, 'hold') && s.hold > 0          % feed-forward hold after a motor start
  s.hold = s.hold - Ts;
  if e < 0.5, u = min(u, s.cap); s.integ = min(s.integ, s.cap); end
end
target = u + s.sd;
code = min(max(round(target/p.lsb), 0), p.nmax);
s.sd = target - code*p.lsb;
end
