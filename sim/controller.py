"""
Controller logic intended for the ESP32 (v0.3; C++ port in firmware/elc_core.h).

  * FastELC        - PI frequency loop executed once per measured grid period,
                     quantized to a 5-stage binary dump bank with first-order
                     sigma-delta (integral cycles); supports a feed-forward
                     step on the integrator (bumpless).
  * DemandManager  - edge demand manager (1 s): shed / admit / defer / rotate.
                     Surplus = MEASURED dump power. Motor admission is
                     model-based (Thevenin model of the alternator, dump load
                     INCLUDED): start power, start duration vs. UV-relay curve,
                     and continuous apparent-power (kVA) limit. Optional
                     productive-use window in which the mill pre-empts a feeder.
  * StaticUFLS     - baseline 2: staged UF load shedding with staged
                     restoration (one stage every t_step) and lock-out of a
                     stage after two operations within 30 min.
  * Protection     - backup relay: UF/OF/UV/OV, common to all schemes.
"""
from dataclasses import dataclass


@dataclass
class PIParams:
    f_ref: float = 60.0
    Kp: float = 1200.0       # W/Hz
    Ki: float = 2400.0       # W/(Hz s)
    P_dump_max: float = 6000.0
    n_stages: int = 5


class FastELC:
    def __init__(self, prm: PIParams):
        self.p = prm
        self.integ = 0.0
        self.sd_err = 0.0
        self.nmax = 2 ** prm.n_stages - 1
        self.lsb = prm.P_dump_max / self.nmax
        self.cap, self.hold_left = None, 0.0

    def feedforward(self, dP, hold=0.0):
        """Motor start: remove dP watts from the dump command at once and keep
        the command at least dP below its pre-start value for `hold` seconds
        (the PI may still raise it if f exceeds f_ref + 0.5 Hz)."""
        u0 = self.integ
        self.integ = max(self.integ - dP, 0.0)
        self.cap, self.hold_left = max(u0 - dP, 0.0), hold

    def step(self, f_meas, Ts):
        p = self.p
        e = f_meas - p.f_ref
        u = p.Kp * e + self.integ
        if (0.0 < u < p.P_dump_max) or (u >= p.P_dump_max and e < 0) or (u <= 0 and e > 0):
            self.integ += p.Ki * e * Ts
        u = min(max(u, 0.0), p.P_dump_max)
        if self.hold_left > 0.0:
            self.hold_left -= Ts
            if e < 0.5:
                u = min(u, self.cap)
                self.integ = min(self.integ, self.cap)
        target = u + self.sd_err
        code = int(min(max(round(target / self.lsb), 0), self.nmax))
        self.sd_err = target - code * self.lsb
        return code


@dataclass
class Group:
    name: str
    prio: float
    kind: str                 # 'critical' | 'feeder' | 'deferrable'
    P_est: float = 0.0
    on: bool = True
    shed_since: float = -1.0
    last_off: float = -1e9


class DemandManager:
    def __init__(self, groups, reserve=250.0, f_shed=59.3, f_fast=58.5,
                 t_restore=30.0, slot=900.0, v_stall=0.65, t_uv=2.0,
                 uv_margin=0.6, s_max_pu=1.05, mill_window=None):
        self.g = {gr.name: gr for gr in groups}
        self.reserve, self.f_shed, self.f_fast = reserve, f_shed, f_fast
        self.t_restore, self.slot = t_restore, slot
        self.v_stall, self.t_uv, self.uv_margin = v_stall, t_uv, uv_margin
        self.s_max_pu = s_max_pu
        self.t_ready = 120.0        # no admission while the ELC settles after start-up
        self.mill_window = mill_window          # (h0, h1) or None
        self.low_cnt = self.surplus_cnt = 0.0
        self.grace_until = -1.0
        self.last_slot = -1
        self.pending_learn = None
        self.log = []
        self.predict = None      # callable(Y_cons, Y_dump, name) -> (V, P_tot, t_acc)
        self.P_run, self.Q_run = {}, {}
        self.refused = {'power': 0, 'uv': 0, 'current': 0, 'backoff': 0}
        self.ff_request = 0.0    # feed-forward [W] to be applied by the ELC
        self.ff_hold = 0.0
        # model correction: each failed start inflates the predicted start
        # power of that motor by 25 % (the model under-estimated it)
        self.k_corr = {}
        self.preempted = None
        # start-failure back-off: a protection trip or a shed within 10 s of a
        # motor admission counts as a failed start (model mismatch); that motor
        # is then blocked 30 min, doubling after each consecutive failure.
        self.last_start = None
        self.block_until, self.fails = {}, {}

    def _switch(self, gr, state, t, P_cons):
        if gr.on != state:
            gr.on = state
            gr.shed_since = -1.0 if state else t
            if not state:
                gr.last_off = t
            self.pending_learn = (gr, P_cons, t)
            self.log.append((t, gr.name, state))

    def _prio(self, gr, t):
        if gr.name == 'mill' and self.mill_window:
            h = (t / 3600.0) % 24
            if self.mill_window[0] <= h < self.mill_window[1]:
                return 1.5                       # above residential feeders
        return gr.prio

    def step(self, t, f_avg, P_dump, P_gen, Q_gen, S_b, Y_cons, Y_dump, requests,
             connected=True):
        G = self.g
        P_cons = P_gen - P_dump
        surplus = P_dump
        if self.last_start is not None and t - self.last_start[1] > 10.0:
            self.fails[self.last_start[0]] = 0          # successful start
            self.k_corr[self.last_start[0]] = 1.0       # ... resets the model correction
            self.last_start = None
        if self.last_start is not None and not connected:
            self._start_failed(t)
        if not connected:
            for gr in G.values():
                if gr.kind != 'critical' and gr.on:
                    gr.on, gr.shed_since = False, t
            self.pending_learn = None
            self.low_cnt = self.surplus_cnt = 0.0
            self.grace_until = t + 5.0
            return
        if self.pending_learn and t - self.pending_learn[2] >= 2.0:
            gr, Pb, _ = self.pending_learn
            dP = abs(P_cons - Pb)
            if dP > 30 and gr.kind != 'deferrable':
                gr.P_est = 0.5 * (gr.P_est + dP) if gr.P_est > 0 else dP
            self.pending_learn = None
        for gr in G.values():
            if gr.kind == 'deferrable' and not requests.get(gr.name, False):
                gr.on = False
        # ---- shed ---------------------------------------------------------------
        in_grace = t < self.grace_until
        if f_avg < 57.5 or (not in_grace and f_avg < self.f_fast):
            self.low_cnt = 99.0
        elif not in_grace and f_avg < self.f_shed and surplus < self.reserve:
            self.low_cnt += 1.0
        else:
            self.low_cnt = 0.0
        if self.low_cnt >= 1.0:
            cands = [gr for gr in G.values() if gr.on and gr.kind != 'critical']
            if cands:
                if self.last_start is not None:
                    self._start_failed(t)
                cands.sort(key=lambda x: (-self._prio(x, t), x.kind != 'deferrable', x.last_off))
                self._switch(cands[0], False, t, P_cons)
                self.low_cnt = self.surplus_cnt = 0.0
                return
        # ---- admit ----------------------------------------------------------------
        self.surplus_cnt = self.surplus_cnt + 1.0 if (surplus > self.reserve + 150 and f_avg > 59.6) else 0.0
        if self.surplus_cnt >= self.t_restore and t >= self.t_ready:
            off = [gr for gr in G.values() if not gr.on and
                   (gr.kind != 'deferrable' or requests.get(gr.name, False))]
            off.sort(key=lambda x: (self._prio(x, t), x.shed_since))
            for gr in off:
                if gr.kind != 'deferrable':
                    if surplus <= (gr.P_est if gr.P_est > 0 else 500.0) + self.reserve:
                        continue
                    self._switch(gr, True, t, P_cons)
                    self.surplus_cnt = 0.0
                    break
                if t < self.block_until.get(gr.name, -1.0):
                    self.refused['backoff'] += 1
                    continue
                ok, why = self._motor_ok(gr, surplus, P_gen, Q_gen, S_b, Y_cons, Y_dump)
                if not ok:
                    self.refused[why] += 1
                    if why == 'power' and self._prio(gr, t) < 2 and self.preempted is None:
                        self._preempt(gr, t, surplus, P_cons)
                    continue
                V_st, P_need, t_acc = self.predict(Y_cons, Y_dump, gr.name)
                P_need *= self.k_corr.get(gr.name, 1.0)
                # feed-forward: open dump stages worth the extra shaft power of
                # the start (+ reserve) and hold them open for 1.5 t_acc/V^2
                self.ff_request = min(P_dump, max(0.0, P_need + self.reserve))
                self.ff_hold = 1.5 * t_acc
                self._switch(gr, True, t, P_cons)
                self.last_start = (gr.name, t)
                self.grace_until = t + 4.0
                self.surplus_cnt = 0.0
                break
        # ---- rotate --------------------------------------------------------------
        slot_idx = int(t // self.slot)
        if slot_idx != self.last_slot:
            self.last_slot = slot_idx
            feeders = [gr for gr in G.values() if gr.kind == 'feeder']
            shed = [gr for gr in feeders if not gr.on]
            live = [gr for gr in feeders if gr.on]
            if shed and live:
                waiting = min(shed, key=lambda x: x.shed_since)
                if t - waiting.shed_since >= 0.9 * self.slot:
                    nxt = min(live, key=lambda x: x.last_off)
                    self._switch(nxt, False, t, P_cons)
                    waiting.on, waiting.shed_since = True, -1.0
                    self.log.append((t, waiting.name, True))
                    self.pending_learn = None
        if self.preempted is not None and not G['mill'].on and not requests.get('mill', False):
            self.preempted = None

    def _start_failed(self, t):
        name = self.last_start[0]
        n = self.fails.get(name, 0) + 1
        self.fails[name] = n
        self.block_until[name] = t + 1800.0 * 2 ** (n - 1)
        self.k_corr[name] = 1.25 * self.k_corr.get(name, 1.0)
        self.log.append((t, name, 'start_failed'))
        self.last_start = None

    def _motor_ok(self, gr, surplus, P_gen, Q_gen, S_b, Y_cons, Y_dump):
        if surplus <= self.P_run[gr.name] + self.reserve:
            return False, 'power'
        # continuous stator-current limit with the motor running. The ELC keeps
        # P ~ P_gen (dump shrinks by P_run), but the motor adds Q and the
        # terminal voltage sags, so I = S/V is predicted, not just kVA.
        I_run = self.predict_run(Y_cons, P_gen, gr.name)
        if I_run > self.s_max_pu:
            return False, 'current'
        V_st, P_need, t_acc = self.predict(Y_cons, Y_dump, gr.name)
        if V_st < self.v_stall or t_acc > self.uv_margin * self.t_uv:
            return False, 'uv'
        # the dump must be able to cover the extra shaft power of the start
        if P_need * self.k_corr.get(gr.name, 1.0) + self.reserve > surplus:
            return False, 'power'
        return True, ''

    def _preempt(self, gr, t, surplus, P_cons):
        """Productive-use window: open the feeder that was shed least recently
        if that frees enough power for the motor."""
        live = [f for f in self.g.values() if f.kind == 'feeder' and f.on]
        if not live:
            return
        f = min(live, key=lambda x: x.last_off)
        if surplus + f.P_est > self.P_run[gr.name] + self.reserve:
            self._switch(f, False, t, P_cons)
            self.preempted = f.name


class StaticUFLS:
    """Staged UF shedding with static priorities, STAGED restoration (one
    stage every t_step after f > f_restore) and lock-out of a stage after two
    shedding operations within 30 min (released after 60 min)."""
    STAGES = [(59.0, 0.5, ('mill', 'pump')), (58.5, 0.5, ('feeder_C',)),
              (58.0, 0.5, ('feeder_B',))]

    def __init__(self, t_first=120.0, t_step=180.0, f_restore=59.8):
        self.cnt = [0.0] * len(self.STAGES)
        self.shed = [False] * len(self.STAGES)
        self.hist = [[] for _ in self.STAGES]
        self.lock_until = [-1.0] * len(self.STAGES)
        self.ok_cnt = 0.0
        self.last_restore = -1e9
        self.t_first, self.t_step, self.f_restore = t_first, t_step, f_restore

    def step(self, t, f, dt):
        for i, (fs, td, _) in enumerate(self.STAGES):
            self.cnt[i] = self.cnt[i] + dt if f < fs else 0.0
            if self.cnt[i] >= td and not self.shed[i]:
                self.shed[i] = True
                self.hist[i] = [x for x in self.hist[i] if t - x < 1800] + [t]
                if len(self.hist[i]) >= 2:
                    self.lock_until[i] = t + 3600.0
                self.ok_cnt = 0.0
        if any(self.shed):
            self.ok_cnt = self.ok_cnt + dt if f > self.f_restore else 0.0
            if self.ok_cnt >= self.t_first and t - self.last_restore >= self.t_step:
                # restore the highest-priority shed stage that is not locked out
                for i in reversed(range(len(self.STAGES))):
                    if self.shed[i] and t >= self.lock_until[i]:
                        self.shed[i] = False
                        self.last_restore = t
                        break
        out = set()
        for i, (_, _, names) in enumerate(self.STAGES):
            if self.shed[i]:
                out |= set(names)
        return out


class Protection:
    """Backup consumer relay: UF 57 Hz/2 s and 55 Hz inst.; OF 66 Hz/1 s;
    UV 0.75 pu/2 s; OV 1.15 pu/0.05 s. Trips all consumer feeders."""

    def __init__(self, t_reclose=600.0):
        self.t_reclose = t_reclose
        self.c_uf = self.c_of = self.c_uv = self.c_ov = 0.0
        self.tripped_at = None
        self.trips = []

    def step(self, t, f, v, dt):
        if self.tripped_at is not None:
            if t - self.tripped_at >= self.t_reclose:
                self.tripped_at = None
            return False
        self.c_uf = self.c_uf + dt if f < 57.0 else 0.0
        self.c_of = self.c_of + dt if f > 66.0 else 0.0
        self.c_uv = self.c_uv + dt if v < 0.75 else 0.0
        self.c_ov = self.c_ov + dt if v > 1.15 else 0.0
        cause = None
        if self.c_uf >= 2.0 or f < 55.0:
            cause = 'UF'
        elif self.c_of >= 1.0:
            cause = 'OF'
        elif self.c_uv >= 2.0:
            cause = 'UV'
        elif self.c_ov >= 0.05:
            cause = 'OV'
        if cause:
            self.tripped_at = t
            self.trips.append((t, cause))
            self.c_uf = self.c_of = self.c_uv = self.c_ov = 0.0
            return False
        return True
