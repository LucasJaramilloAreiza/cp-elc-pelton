function R = run_daily(scheme, q_scale, h0, h1, pfc)
% RUN_DAILY  24-h SIL run (v0.3). scheme = 'classic' | 'ufls' | 'dsm'.
% Optional h0,h1 [hours]: simulate only a window (quick checks).
% Optional pfc: running PF of the motors after correction capacitors (e.g. 0.95).
% PRELIMINARY - assumed parameters. Port of sim/simulate.py:daily().
if nargin < 3 || isempty(h0), h0 = 0; end
if nargin < 4 || isempty(h1), h1 = 24; end
if nargin < 5, pfc = []; end
p = elc_params(q_scale); L = load_profiles(); dt = 1/60;
if ~isempty(pfc), L.MILL(2) = pfc; L.PUMP(2) = pfc; end
mill = motor_new(p, L.MILL); pump = motor_new(p, L.PUMP);
% --- backup consumer relay: UF 57 Hz/2 s, 55 Hz inst., OF 66 Hz/1 s,
%     UV 0.75 pu/2 s, OV 1.15 pu/50 ms
pr.trec = 600; if strcmp(scheme,'dsm'), pr.trec = 60; end
pr.cuf = 0; pr.cof = 0; pr.cuv = 0; pr.cov = 0; pr.tt = -inf; pr.trips = 0;
% --- static UFLS with staged restoration and lock-out after 2 operations/30 min
uf.st = [59.0 0.5; 58.5 0.5; 58.0 0.5]; uf.grp = {[5 6], 4, 3};
uf.cnt = zeros(3,1); uf.shed = false(1,3); uf.ok = 0; uf.last = -1e9;
uf.hist = {[], [], []}; uf.lock = -ones(1,3);
% --- DSM state. groups: 1 crit, 2-4 feeders A-C, 5 pump, 6 mill
d.on = [true true true true false false]; d.prio = [1 2 2 2 3 4];
d.kind = [0 1 1 1 2 2]; d.Pest = [0 1000 1000 1000 750 1500];
d.shed_since = -ones(1,6); d.last_off = -1e9*ones(1,6);
d.low = 0; d.sur = 0; d.grace = -1; d.slot = -1; d.learn = []; d.ops = 0;
d.Prun = [0 0 0 0 L.PUMP(1) L.MILL(1)];
d.Yst = {0,0,0,0,pump.Yst,mill.Yst}; d.Yrun = {0,0,0,0,pump.Yrun,mill.Yrun};
d.tacc = [0 0 0 0 L.PUMP(5) L.MILL(5)];
d.ff = 0; d.refused = [0 0 0 0];        % power, uv, current, back-off
d.ls = [];  d.block = -ones(1,6); d.fails = zeros(1,6);   % start-failure back-off
d.kcorr = ones(1,6); d.ffhold = 0;                          % start-model correction
% --- PI
code = 10; s.integ = code*p.lsb; s.sd = 0; s.cap = 0; s.hold = 0;
w = p.wn; V = 1; I = 0.6;
mill_left = L.MILL_JOBS(:,2)'*60; pump_done = 0;
acc = zeros(1,4); Ereq = zeros(1,2); ENS = zeros(1,2); Ton = zeros(1,2);
Edump = 0; Egen = 0; Econs = 0; Iacc = 0; In = 0; Imax = 0; tover = 0;
fmin = 99; vmin = 9; randn('seed', 107);
k0 = round(h0*3600/dt); k1 = round(h1*3600/dt) - 1;
for k = k0:k1
  t = k*dt; m = min(floor(t/60), 1439) + 1; hr = t/3600;
  job = find(hr >= L.MILL_JOBS(:,1)' & mill_left > 0, 1);
  mreq = ~isempty(job);
  if strcmp(scheme, 'dsm'), preq = pump_done < L.PUMP_H*3600;
  else, preq = hr >= L.PUMP_TIMER(1) && hr < L.PUMP_TIMER(2); end
  f = w*(p.poles/2)/(2*pi); fm = f + 0.02*randn;
  [code, s] = pi_step(s, p, fm, 1/max(fm,1));
  % backup relay
  conn = t - pr.tt >= pr.trec;
  if conn
    pr.cuf = (f < 57)*(pr.cuf + dt); pr.cof = (f > 66)*(pr.cof + dt);
    pr.cuv = (V < 0.75)*(pr.cuv + dt); pr.cov = (V > 1.15)*(pr.cov + dt);
    if pr.cuf >= 2 || f < 55 || pr.cof >= 1 || pr.cuv >= 2 || pr.cov >= 0.05
      pr.tt = t; pr.trips = pr.trips + 1; pr.cuf = 0; pr.cof = 0; pr.cuv = 0; pr.cov = 0; conn = false;
    end
  end
  if strcmp(scheme, 'dsm')
    on = d.on; on(6) = on(6) && mreq; on(5) = on(5) && preq;
  else
    on = [true true true true preq mreq];
    if strcmp(scheme, 'ufls')
      uf = ufls_step(uf, t, f, dt);
      for i = 1:3, if uf.shed(i), on(uf.grp{i}) = false; end, end
    end
  end
  if ~conn, on(:) = false; end
  Pres = L.res(m,:); Pc = L.crit(m);
  Gr = (Pc*on(1) + Pres*on(2:4)')/p.Sb;
  [Ym, mill] = motor_update(mill, t, on(6), V, dt);
  [Yp, pump] = motor_update(pump, t, on(5), V, dt);
  Yc = Gr + Ym + Yp; Yd = code*p.lsb/p.Sb; Y = Yc + Yd;
  [V, I] = plant_terminal(p, f, Y, I, 2); V2 = V^2;
  Pd = V2*code*p.lsb; Pcons = V2*real(Yc)*p.Sb; Pe = Pcons + Pd;
  Pm = plant_torque(p, w)*w;
  w = max(1, w + dt*(Pm - Pe - p.Ra*I^2*p.Sb - p.P0)/(p.J*max(w,1)));
  % energy NOT served at nominal voltage; time availability
  Ereq = Ereq + [Pc sum(Pres)]*dt;
  ENS = ENS + [Pc*~on(1), Pres*~on(2:4)']*dt;
  Ton = Ton + [on(1), sum(on(2:4))/3]*dt;
  if mill.state == 2 && ~isempty(job), mill_left(job) = mill_left(job) - dt; end
  if pump.state == 2, pump_done = pump_done + dt; end
  Edump = Edump + Pd*dt; Egen = Egen + Pe*dt; Econs = Econs + Pcons*dt;
  Iacc = Iacc + I; In = In + 1;
  if In == 3600, Imax = max(Imax, Iacc/In); tover = tover + 60*(Iacc/In > 1.05); Iacc = 0; In = 0; end
  if conn, fmin = min(fmin, f); vmin = min(vmin, V); end
  acc = acc + [fm, Pd*(1 + 0.01*randn), Pe*(1 + 0.01*randn), 1];
  if mod(k + 1, 60) == 0
    if strcmp(scheme, 'dsm')
      d = dsm_step(d, t, acc(1)/acc(4), acc(2)/acc(4), acc(3)/acc(4), Yc, Yd, [mreq preq], conn, p);
      if d.ff > 0   % dump feed-forward, held for d.ffhold seconds
        s.cap = max(s.integ - d.ff, 0); s.integ = s.cap; s.hold = d.ffhold; d.ff = 0;
      end
    end
    acc(:) = 0;
  end
end
kwh = 1/3.6e6; T = (k1 - k0 + 1)*dt;
R.scheme = scheme; R.q = q_scale; R.trips = pr.trips;
R.crit_time_avail = 100*Ton(1)/T; R.res_time_avail = 100*Ton(2)/T;
R.ENS_pct_crit = 100*ENS(1)/Ereq(1); R.ENS_pct_res = 100*ENS(2)/Ereq(2);
R.E_cons_kWh = Econs*kwh; R.E_dump_kWh = Edump*kwh; R.E_gen_kWh = Egen*kwh;
R.mill_done_pct = 100*(1 - sum(max(mill_left, 0))/(60*sum(L.MILL_JOBS(:,2))));
R.pump_h = pump_done/3600; R.I_max_1min = Imax; R.t_over_105_min = tover/60;
R.fmin = fmin; R.vmin = vmin; R.dsm_ops = d.ops; R.dsm_refused = d.refused;
end

function uf = ufls_step(uf, t, f, dt)
for i = 1:3
  if f < uf.st(i,1), uf.cnt(i) = uf.cnt(i) + dt; else, uf.cnt(i) = 0; end
  if uf.cnt(i) >= uf.st(i,2) && ~uf.shed(i)
    uf.shed(i) = true; h = uf.hist{i}; h = [h(t - h < 1800) t]; uf.hist{i} = h;
    if numel(h) >= 2, uf.lock(i) = t + 3600; end
    uf.ok = 0;
  end
end
if any(uf.shed)
  if f > 59.8, uf.ok = uf.ok + dt; else, uf.ok = 0; end
  if uf.ok >= 120 && t - uf.last >= 180
    for i = 3:-1:1
      if uf.shed(i) && t >= uf.lock(i), uf.shed(i) = false; uf.last = t; break; end
    end
  end
end
end

function d = dsm_step(d, t, f, Pdump, Pgen, Ycons, Ydump, req, conn, p)
% Edge demand manager (1 s): shed / admit / defer / rotate. Groups as in run_daily.
Pc = Pgen - Pdump; sur = Pdump; reserve = 250;
if ~isempty(d.ls) && t - d.ls(2) > 10, d.fails(d.ls(1)) = 0; d.kcorr(d.ls(1)) = 1; d.ls = []; end   % start succeeded
if ~isempty(d.ls) && ~conn, d = start_failed(d, t); end
if ~conn
  idx = d.kind > 0 & d.on; d.on(idx) = false; d.shed_since(idx) = t;
  d.learn = []; d.low = 0; d.sur = 0; d.grace = t + 5; return;
end
if ~isempty(d.learn) && t - d.learn(3) >= 2
  g = d.learn(1); dP = abs(Pc - d.learn(2));
  if dP > 30 && d.kind(g) ~= 2, d.Pest(g) = 0.5*(d.Pest(g) + dP); end
  d.learn = [];
end
d.on(5) = d.on(5) && req(2); d.on(6) = d.on(6) && req(1);
grace = t < d.grace;
if f < 57.5 || (~grace && f < 58.5), d.low = 99;
elseif ~grace && f < 59.3 && sur < reserve, d.low = d.low + 1;
else, d.low = 0; end
if d.low >= 1
  c = find(d.on & d.kind > 0);
  if ~isempty(c)
    if ~isempty(d.ls), d = start_failed(d, t); end
    key = -d.prio(c)*1e12 + (d.kind(c) ~= 2)*1e10 + d.last_off(c);
    [~, i] = min(key); g = c(i);
    d = sw(d, g, false, t, Pc); d.low = 0; d.sur = 0; return;
  end
end
if sur > reserve + 150 && f > 59.6, d.sur = d.sur + 1; else, d.sur = 0; end
if d.sur >= 30 && t >= 120      % no admission while the ELC settles after start-up
  want = ~d.on & (d.kind < 2 | [0 0 0 0 req(2) req(1)]);
  c = find(want);
  [~, o] = sortrows([d.prio(c)' d.shed_since(c)']); c = c(o);
  for g = c
    if d.kind(g) < 2
      if sur <= d.Pest(g) + reserve, continue; end
    else
      if t < d.block(g), d.refused(4) = d.refused(4) + 1; continue; end
      % (1) running power must fit the measured surplus (dump power)
      if sur <= d.Prun(g) + reserve, d.refused(1) = d.refused(1) + 1; continue; end
      % (2) stator current with the motor running (ELC holds P, motor adds Q, V sags)
      if predict_run(p, Ycons, Pgen, d.Yrun{g}) > 1.05, d.refused(3) = d.refused(3) + 1; continue; end
      % (3) start with consumers AND dump connected: stall and UV-relay curve
      Y0 = Ycons + Ydump; Yt = Y0 + d.Yst{g};
      [Vp, Ip] = plant_terminal(p, 60, Yt, 1, 8);
      if Vp < 0.65 || d.tacc(g)/Vp^2 > 0.6*2.0, d.refused(2) = d.refused(2) + 1; continue; end
      % (4) extra shaft power of the start (terminal + copper losses) must fit the dump
      [V0, I0] = plant_terminal(p, 60, Y0, 1, 8);
      Pneed = d.kcorr(g)*((Vp^2*real(Yt) - V0^2*real(Y0))*p.Sb + p.Ra*(Ip^2 - I0^2)*p.Sb);
      if Pneed + reserve > sur, d.refused(1) = d.refused(1) + 1; continue; end
      d.ff = Pneed + reserve; d.ffhold = 1.5*d.tacc(g)/Vp^2;   % dump feed-forward + hold
    end
    d = sw(d, g, true, t, Pc);
    if d.kind(g) == 2, d.grace = t + 4; d.ls = [g t]; end
    d.sur = 0; break;
  end
end
slot = floor(t/900);
if slot ~= d.slot
  d.slot = slot; fe = 2:4;
  shed = fe(~d.on(fe)); live = fe(d.on(fe));
  if ~isempty(shed) && ~isempty(live)
    [~, i] = min(d.shed_since(shed)); wt = shed(i);
    if t - d.shed_since(wt) >= 810
      [~, j] = min(d.last_off(live)); d = sw(d, live(j), false, t, Pc);
      d.on(wt) = true; d.shed_since(wt) = -1; d.learn = []; d.ops = d.ops + 1;
    end
  end
end
end

function I = predict_run(p, Ycons, Pgen, Yrun)
% Stator current with the motor running: the ELC holds P at its measured
% average Pgen (dump shrinks), the motor adds Q and the voltage sags.
Ppu = Pgen/p.Sb; Yl = Ycons + Yrun; V = 1; I = 1;
for n = 1:8
  Gd = max(0, Ppu/V^2 - real(Yl));
  [V, I] = plant_terminal(p, 60, Yl + Gd, I, 8);
end
end

function d = start_failed(d, t)
% trip or shed within 10 s of a motor admission: block 30 min, doubling
g = d.ls(1); d.fails(g) = d.fails(g) + 1;
d.block(g) = t + 1800*2^(d.fails(g) - 1); d.ls = [];
d.kcorr(g) = 1.25*d.kcorr(g);   % the model under-estimated the start
end

function d = sw(d, g, st, t, Pc)
if d.on(g) ~= st
  d.on(g) = st; d.ops = d.ops + 1;
  if st, d.shed_since(g) = -1; else, d.shed_since(g) = t; d.last_off(g) = t; end
  d.learn = [g Pc t];
end
end
