function [out, os_t] = sim_transient(T, Pload, mspec, t_on, mode, freeze_t, wd, osr)
% SIM_TRANSIENT  Fast transient (dt = 1 ms), controller once per measured period.
%  Pload : function handle P(t) [W] of resistive consumer load
%  mspec : motor spec [P pf kst pfst tacc] or [] ; t_on: motor switch-on time
%  mode  : 'elc' | 'ballast' ; freeze_t: controller hang time ([] = none)
%  wd    : watchdog timeout [s] ([] = none) -> NC contactor connects full bank
%  osr   : [f_set t_delay t_close] independent over-speed relay + deflector ([] = none)
if nargin < 3, mspec = []; end
if nargin < 4, t_on = inf; end
if nargin < 5, mode = 'elc'; end
if nargin < 6, freeze_t = []; end
if nargin < 7, wd = []; end
if nargin < 8, osr = []; end
p = elc_params(1.0); dt = 1e-3; n = round(T/dt);
code = round((plant_avail(p) - Pload(0))/p.lsb);
s.integ = code*p.lsb; s.sd = 0;
hasm = ~isempty(mspec); if hasm, m = motor_new(p, mspec); end
w = p.wn; V = 1; I = 0.8; ph = 0; jet = 1; oscnt = 0; os_t = []; fs = false;
out = zeros(n, 5);
randn('seed', 1);
for k = 1:n
  t = (k-1)*dt;
  f = w*(p.poles/2)/(2*pi);
  ph = ph + f*dt;
  frozen = ~isempty(freeze_t) && t >= freeze_t;
  if ~isempty(wd) && frozen && t >= freeze_t + wd, fs = true; end
  if ph >= 1
    ph = ph - 1;
    if strcmp(mode, 'elc') && ~frozen
      [code, s] = pi_step(s, p, f + 0.02*randn, 1/f);
    end
  end
  c = code; if fs, c = p.nmax; end
  if ~isempty(osr) && isempty(os_t)
    if f > osr(1), oscnt = oscnt + dt; else, oscnt = 0; end
    if oscnt >= osr(2), os_t = t; end
  end
  if ~isempty(os_t), jet = max(0, 1 - (t - os_t)/osr(3)); end
  Y = Pload(t)/p.Sb + c*p.lsb/p.Sb;
  if hasm, [Ym, m] = motor_update(m, t, t >= t_on, V, dt); Y = Y + Ym; end
  [V, I] = plant_terminal(p, f, Y, I, 2);
  Pe = V^2*real(Y)*p.Sb;
  Pm = plant_torque(p, w, p.q_scale*jet)*w;
  w = w + dt*(Pm - Pe - p.Ra*I^2*p.Sb - p.P0)/(p.J*max(w, 1));
  out(k,:) = [t f V c*p.lsb*V^2 Pe];
end
end
