"""
Software-in-the-loop (SIL) simulation v0.3 of the turbine-alternator-ELC plant.
Schemes (all with the same PI-ELC and backup relay):
   classic : manual re-closure after 10 min; users retry pending loads
   ufls    : + staged UF load shedding, staged restoration, lock-out
   dsm     : proposed edge demand manager (sequenced automatic restart)
Scenarios: S1 load rejection, S2 mill start, S3 24-h (wet/dry), S5 controller
failure, S6 black start. Sensitivity runs in sensitivity.py.

PRELIMINARY: ASSUMED parameters (plant.py, loads.py). NOT PIL, NOT field data.
Usage: python3 simulate.py   (about 5-6 min on 4 cores)
"""
import json
import math
import numpy as np
from plant import (PlantParams, turbine_torque_gen_side, freq_from_speed,
                   solve_terminal, available_power, motor_admittance, emf)
from controller import FastELC, PIParams, DemandManager, Group, StaticUFLS, Protection
import loads as L

FEEDERS = ('feeder_A', 'feeder_B', 'feeder_C')


class Motor:
    """Single-phase induction motor: off -> start (locked-rotor admittance,
    acceleration rate V^2/t_acc, stall below 0.6 pu) -> run. A stalled start
    is tripped by the motor overload after 4 t_acc; user lock-out 120 s."""

    def __init__(self, p, spec):
        self.spec = spec
        self.Y_run = motor_admittance(p, spec['P'], spec['pf'])
        self.Y_st = motor_admittance(p, spec['P'], spec['pf'], True, spec['k_st'], spec['pf_st'])
        self.state, self.prog, self.t_in, self.lock_until = 'off', 0.0, 0.0, -1.0
        self.starts = self.failed = 0

    def update(self, t, cmd_on, V, dt):
        if not cmd_on or t < self.lock_until:
            self.state = 'off'
            return 0j
        if self.state == 'off':
            self.state, self.prog, self.t_in = 'start', 0.0, 0.0
            self.starts += 1
        if self.state == 'start':
            self.t_in += dt
            if V >= 0.6:
                self.prog += dt * V * V / self.spec['t_acc']
            if self.prog >= 1.0:
                self.state = 'run'
            elif self.t_in > 4 * self.spec['t_acc']:
                self.state, self.lock_until = 'off', t + 120.0
                self.failed += 1
                return 0j
            return self.Y_st
        return self.Y_run


def make_predictor(p, specs):
    Yst = {n: motor_admittance(p, s['P'], s['pf'], True, s['k_st'], s['pf_st']) for n, s in specs.items()}
    Yrun = {n: motor_admittance(p, s['P'], s['pf']) for n, s in specs.items()}

    def predict(Y_cons, Y_dump, name):
        """Start of motor `name` with present consumers AND dump connected.
        Returns (V, P_need, t_acc_eff): P_need is the extra SHAFT power the
        start needs, terminal power plus the copper-loss increase
        R_a(|I_st|^2 - |I_pre|^2) S_b, relative to the pre-event state."""
        Yt = Y_cons + Y_dump + Yst[name]
        V, I = solve_terminal(p, p.f_n, Yt, I_guess=1.0, iters=8)
        V0, I0 = solve_terminal(p, p.f_n, Y_cons + Y_dump, I_guess=1.0, iters=8)
        P_term = V * V * Yt.real * p.S_b
        P_term0 = V0 * V0 * (Y_cons + Y_dump).real * p.S_b
        P_need = P_term - P_term0 + p.R_a * (I * I - I0 * I0) * p.S_b
        return V, P_need, specs[name]['t_acc'] / max(V * V, 1e-3)

    def predict_run(Y_cons, P_gen, name):
        """Steady state with motor `name` running. The ELC holds the generated
        active power at its measured 1-s average P_gen (the dump shrinks), the
        motor adds reactive power and the voltage sags. Returns |I| [pu]."""
        P_pu = P_gen / p.S_b
        Yl = Y_cons + Yrun[name]
        V, I = 1.0, 1.0
        for _ in range(8):
            G_d = max(0.0, P_pu / (V * V) - Yl.real)
            V, I = solve_terminal(p, p.f_n, Yl + G_d, I_guess=I, iters=8)
        return abs(I)
    predict.run = predict_run
    return predict


def daily(scheme='dsm', q_scale=1.0, seed=7, f_noise=0.02, p_noise=0.01,
          overrides=None, mill_window=None, mill_spec=None, pfc=None):
    """pfc: running power factor after correction capacitors (None = none)."""
    p = PlantParams(q_scale=q_scale, **(overrides or {}))
    mill_spec = dict(mill_spec or L.MILL)
    pump_spec = dict(L.PUMP)
    if pfc:
        mill_spec['pf'] = pump_spec['pf'] = pfc
    specs = {'mill': mill_spec, 'pump': pump_spec}
    dt = 1.0 / 60.0
    rng = np.random.default_rng(seed + 100)
    prof = L.build_profiles(seed)
    elc = FastELC(PIParams(P_dump_max=p.P_dump_max, n_stages=p.n_stages))
    prot = Protection(t_reclose=60.0 if scheme == 'dsm' else 600.0)
    ufls = StaticUFLS() if scheme == 'ufls' else None
    groups = [Group('critical', 1, 'critical'),
              Group('feeder_A', 2, 'feeder', 1000.0), Group('feeder_B', 2, 'feeder', 1000.0),
              Group('feeder_C', 2, 'feeder', 1000.0),
              Group('pump', 3, 'deferrable', L.PUMP['P'], on=False),
              Group('mill', 4, 'deferrable', mill_spec['P'], on=False)]
    dsm = DemandManager(groups, mill_window=mill_window)
    # the controller's model always uses the NOMINAL parameters: with
    # `overrides` the plant differs from the model (sensitivity study)
    dsm.predict = make_predictor(PlantParams(q_scale=q_scale), specs)
    dsm.predict_run = dsm.predict.run
    dsm.P_run = {n: s['P'] for n, s in specs.items()}
    dsm.Q_run = {n: s['P'] * math.tan(math.acos(s['pf'])) for n, s in specs.items()}
    G = dsm.g
    mill, pump = Motor(p, mill_spec), Motor(p, pump_spec)
    G_dump_lsb = elc.lsb / p.S_b

    w, code, V, I = p.w_n, 10, 1.0, 0.6
    elc.integ = code * elc.lsb
    n = int(86400 / dt)
    acc = np.zeros(6)   # f, P_dump, P_gen, Q_gen, I, count
    dem = dict.fromkeys(('critical', 'residential'), 0.0)
    ens = dict.fromkeys(dem, 0.0)
    t_on_crit = t_on_res = 0.0
    E_dump = E_gen = E_cons = 0.0
    f_min, v_min = 99.0, 9.0
    I_1min, I_max_1min, t_over = [], 0.0, 0.0
    mill_req_min = sum(m for _, m in L.MILL_JOBS)
    mill_left = [m * 60.0 for _, m in L.MILL_JOBS]
    pump_done = 0.0
    trace = []
    connected = True
    relay_ops = 0
    prev_on = None
    I_acc, I_n = 0.0, 0
    for k in range(n):
        t = k * dt
        m = min(int(t // 60), 1439)
        hr = t / 3600.0
        job = next((j for j, (h0, _) in enumerate(L.MILL_JOBS) if hr >= h0 and mill_left[j] > 0), None)
        mill_req = job is not None
        pump_req = (L.PUMP_TIMER_CLASSIC[0] <= hr < L.PUMP_TIMER_CLASSIC[1]) if scheme != 'dsm' \
            else pump_done < L.PUMP['hours'] * 3600
        f = freq_from_speed(p, w)
        fm = f + f_noise * rng.standard_normal()
        code = elc.step(fm, 1.0 / max(fm, 1.0))
        connected = prot.step(t, f, V, dt)
        if scheme == 'dsm':
            on = {g: G[g].on for g in G}
            on['mill'] = on['mill'] and mill_req
            on['pump'] = on['pump'] and pump_req
        else:
            on = {'critical': True, 'feeder_A': True, 'feeder_B': True, 'feeder_C': True,
                  'mill': mill_req, 'pump': pump_req}
            if ufls is not None:
                for nm in ufls.step(t, f, dt):
                    on[nm] = False
        if not connected:
            on = dict.fromkeys(on, False)
        state = tuple(on.values())
        if prev_on is not None and state != prev_on:
            relay_ops += sum(a != b for a, b in zip(state, prev_on))
        prev_on = state
        Pc = prof['critical'][m]
        Pres = {x: prof[x][m] for x in FEEDERS}
        G_res = (Pc * on['critical'] + sum(Pres[x] * on[x] for x in FEEDERS)) / p.S_b
        Ym = mill.update(t, on['mill'], V, dt)
        Yp = pump.update(t, on['pump'], V, dt)
        Y_cons = G_res + Ym + Yp
        Y_dump = code * G_dump_lsb
        Y = Y_cons + Y_dump
        V, I = solve_terminal(p, f, Y, I, iters=2)
        V2 = V * V
        P_cons = V2 * Y_cons.real * p.S_b
        P_dump = V2 * Y_dump * p.S_b
        Q_gen = -V2 * Y.imag * p.S_b
        Pe = P_cons + P_dump
        Pm = turbine_torque_gen_side(p, w) * w
        w += dt * (Pm - Pe - p.R_a * I * I * p.S_b - p.P0) / (p.J_eq * max(w, 1.0))
        w = max(w, 1.0)
        # ---- bookkeeping (energy NOT served at nominal voltage) ----------------
        Pres_sum = sum(Pres.values())
        dem['critical'] += Pc * dt
        dem['residential'] += Pres_sum * dt
        ens['critical'] += Pc * (not on['critical']) * dt
        ens['residential'] += sum(Pres[x] * (not on[x]) for x in FEEDERS) * dt
        t_on_crit += on['critical'] * dt
        t_on_res += sum(on[x] for x in FEEDERS) / 3.0 * dt
        if mill.state == 'run' and job is not None:
            mill_left[job] -= dt
        if pump.state == 'run':
            pump_done += dt
        E_dump += P_dump * dt
        E_gen += Pe * dt
        E_cons += P_cons * dt
        I_acc += I; I_n += 1
        if I_n == 3600:                       # 60-s average current
            Ia = I_acc / I_n
            I_max_1min = max(I_max_1min, Ia)
            if Ia > 1.05:
                t_over += 60.0
            I_acc, I_n = 0.0, 0
        if connected:
            f_min, v_min = min(f_min, f), min(v_min, V)
        acc += (fm, P_dump * (1 + p_noise * rng.standard_normal()),
                Pe * (1 + p_noise * rng.standard_normal()), Q_gen, I, 1.0)
        if (k + 1) % 60 == 0:
            if scheme == 'dsm':
                c = acc[5]
                dsm.step(t, acc[0] / c, acc[1] / c, acc[2] / c, acc[3] / c, p.S_b,
                         Y_cons, Y_dump, {'mill': mill_req, 'pump': pump_req}, connected)
                if dsm.ff_request > 0:
                    elc.feedforward(dsm.ff_request, dsm.ff_hold)
                    dsm.ff_request = 0.0
            acc[:] = 0.0
        if k % 600 == 0:
            trace.append((t, f, P_cons, P_dump, Pe, int(connected), mill.state == 'run',
                          pump.state == 'run', V, sum(on[x] for x in FEEDERS), I))
    kwh = lambda x: x / 3.6e6
    res = dict(scheme=scheme, q_scale=q_scale, overrides=overrides or {}, mill_window=mill_window, pfc=pfc,
               P_avail=available_power(p),
               trips=len(prot.trips), trip_causes=sorted({c for _, c in prot.trips}),
               first_trip_h=round(prot.trips[0][0] / 3600, 2) if prot.trips else None,
               blackout_min=sum(min(prot.t_reclose, 86400 - x) for x, _ in prot.trips) / 60,
               crit_time_avail=100 * t_on_crit / 86400, res_time_avail=100 * t_on_res / 86400,
               ENS_crit_kWh=kwh(ens['critical']), ENS_res_kWh=kwh(ens['residential']),
               ENS_pct_crit=100 * ens['critical'] / dem['critical'],
               ENS_pct_res=100 * ens['residential'] / dem['residential'],
               demand_res_kWh=kwh(dem['residential']), demand_crit_kWh=kwh(dem['critical']),
               mill_done_pct=100 * (1 - sum(max(x, 0) for x in mill_left) / (60 * mill_req_min)),
               pump_h=pump_done / 3600, motor_starts=mill.starts + pump.starts,
               motor_failed_starts=mill.failed + pump.failed,
               E_cons_kWh=kwh(E_cons), E_dump_kWh=kwh(E_dump), E_gen_kWh=kwh(E_gen),
               I_max_1min=I_max_1min, t_over_105_min=t_over / 60,
               f_min_supplied=f_min, v_min_supplied=v_min, relay_ops=relay_ops,
               dsm_refused=dsm.refused, k_corr=dict(dsm.k_corr))
    return res, np.array(trace, dtype=float)


# ---------------------------------------------------------------------------
def transient(T, P_load_fn, motor_spec=None, motor_on_t=None, mode='elc',
              freeze_t=None, wd_timeout=0.3, os_relay=None, ff=False, dt=1e-3, seed=1,
              overrides=None, q_scale=1.0):
    """Fast transient (1 ms). mode 'elc' | 'ballast'. freeze_t: controller hangs.
    wd_timeout: watchdog -> full dump bank (None = no watchdog). os_relay:
    (f_set, t_delay, t_close) over-speed relay + spring-return deflector.
    ff: dump feed-forward at the motor start (predicted excess power).
    Consumer relay (OV 1.15 pu/50 ms, OF 66 Hz/1 s) is modeled; times reported.
    overrides: plant parameter changes (sensitivity study)."""
    p = PlantParams(q_scale=q_scale, **(overrides or {}))
    rng = np.random.default_rng(seed)
    elc = FastELC(PIParams(P_dump_max=p.P_dump_max, n_stages=p.n_stages))
    P_av = available_power(p)
    code = int(round((P_av - P_load_fn(0.0)) / elc.lsb))
    elc.integ = code * elc.lsb
    motor = Motor(p, motor_spec) if motor_spec else None
    w, V, I, phase = p.w_n, 1.0, 0.8, 0.0
    jet, os_cnt, os_t, failsafe = 1.0, 0.0, None, False
    prot = Protection(t_reclose=1e9)
    out = []
    ff_done = False
    for k in range(int(T / dt)):
        t = k * dt
        f = freq_from_speed(p, w)
        phase += f * dt
        frozen = freeze_t is not None and t >= freeze_t
        if wd_timeout is not None and frozen and t >= freeze_t + wd_timeout:
            failsafe = True
        if motor is not None and ff and not ff_done and t >= motor_on_t:
            # same rule as the demand manager, with the NOMINAL model
            pred = make_predictor(PlantParams(), {'m': motor_spec})
            Yc0 = P_load_fn(t) / p.S_b
            Yd0 = code * elc.lsb / p.S_b
            Vp, P_need, t_eff = pred(complex(Yc0), Yd0, 'm')
            P_d = Yd0 * p.S_b
            ff_amount = min(P_d, max(0.0, P_need + 250.0))
            if ff_amount > 0:
                elc.feedforward(ff_amount, 1.5 * t_eff)
                code = elc.step(f, 0.0)
            ff_done = True
        if phase >= 1.0:
            phase -= 1.0
            if mode == 'elc' and not frozen:
                code = elc.step(f + 0.02 * rng.standard_normal(), 1.0 / f)
        c_eff = elc.nmax if failsafe else code
        if os_relay is not None and os_t is None:
            os_cnt = os_cnt + dt if f > os_relay[0] else 0.0
            if os_cnt >= os_relay[1]:
                os_t = t
        if os_t is not None:
            jet = max(0.0, 1.0 - (t - os_t) / os_relay[2])
        conn = prot.step(t, f, V, dt)
        Y = (P_load_fn(t) / p.S_b) * conn + c_eff * elc.lsb / p.S_b
        if motor is not None:
            Y += motor.update(t, t >= motor_on_t, V, dt)
        V, I = solve_terminal(p, f, Y, I, iters=2)
        Pe = V * V * Y.real * p.S_b
        Pm = turbine_torque_gen_side(p, w, p.q_scale * jet) * w
        w += dt * (Pm - Pe - p.R_a * I * I * p.S_b - p.P0) / (p.J_eq * max(w, 1.0))
        out.append((t, f, V, c_eff * elc.lsb * V * V, Pe, conn))
    trip = prot.trips[0] if prot.trips else None
    return np.array(out), os_t, trip


def black_start(design, T=60.0, dt=1e-3, gate_t=(1.0, 31.0), seed=3):
    """S6. Water admitted by a penstock valve ramp. Harmonic self-excitation
    [ASSUMED behavior]: builds up from residual magnetism (E_res = 0.05 pu) only
    if f > 0.6 f_n and |Y| < 0.5 pu during 0.3 s; collapses if V < 0.35 pu for
    0.3 s. Consumers stay disconnected during the start.
      design 'v02'  : ESP32 supplied by the generator (boots 1.5 s after
                      V > 0.7 pu); NC fail-safe contactor closes the whole dump
                      bank whenever the ESP32 is not running.
      design 'armed': ESP32 on a small battery/supercapacitor; the watchdog is
                      armed only after the first heartbeat; soft-loading (dump
                      held open until V > 0.9 pu, then ramp-limited PI).
    Both have the independent over-speed relay (64 Hz/0.2 s) + deflector (1.5 s)."""
    p = PlantParams()
    rng = np.random.default_rng(seed)
    elc = FastELC(PIParams(P_dump_max=p.P_dump_max, n_stages=p.n_stages))
    w, V, I, phase = 1.0, 0.0, 0.0, 0.0
    excited, c_build, c_coll = False, 0.0, 0.0
    esp_on_t = 0.0 if design == 'armed' else None
    v_ok_since = None
    loading = False
    code, jet, os_cnt, os_t = 0, 1.0, 0.0, None
    out = []
    for k in range(int(T / dt)):
        t = k * dt
        gate = min(max((t - gate_t[0]) / (gate_t[1] - gate_t[0]), 0.0), 1.0)
        f = freq_from_speed(p, w)
        # ---- controller availability -----------------------------------------
        if design == 'v02':
            if v_ok_since is None and V > 0.7:
                v_ok_since = t
            if v_ok_since is not None and V < 0.5:
                v_ok_since = None
            running = v_ok_since is not None and t - v_ok_since >= 1.5
            if not running:
                code = elc.nmax                      # NC fail-safe contactor closed
                elc.integ = 0.0
        else:
            running = True
        phase += f * dt
        if running and phase >= 1.0:
            phase -= 1.0
            if design == 'armed' and not loading:
                loading = excited and V > 0.9
                code = 0
            if design == 'v02' or loading:
                new = elc.step(f + 0.02 * rng.standard_normal(), 1.0 / max(f, 1.0))
                code = min(new, code + 2) if design == 'armed' else new   # soft-loading
        elif phase >= 1.0:
            phase -= 1.0
        # ---- over-speed relay + deflector -------------------------------------
        if os_t is None:
            os_cnt = os_cnt + dt if f > 64.0 else 0.0
            if os_cnt >= 0.2:
                os_t = t
        if os_t is not None:
            jet = max(0.0, 1.0 - (t - os_t) / 1.5)
        # ---- excitation ---------------------------------------------------------
        Y = code * elc.lsb / p.S_b + 0.0
        if not excited:
            c_build = c_build + dt if (f > 0.6 * p.f_n and abs(Y) < 0.5) else 0.0
            if c_build >= 0.3:
                excited = True
            E = 0.05 * f / p.f_n
            Z = complex(p.R_a, p.X_s * f / p.f_n)
            V = E / abs(1 + Z * Y)
            I = V * abs(Y)
        else:
            V, I = solve_terminal(p, f, Y, I, iters=2)
            c_coll = c_coll + dt if V < 0.35 else 0.0
            if c_coll >= 0.3:
                excited = False
        Pe = V * V * Y.real * p.S_b
        Pm = turbine_torque_gen_side(p, w, p.q_scale * jet, gate) * w
        w += dt * (Pm - Pe - p.R_a * I * I * p.S_b - p.P_fw * (w / p.w_n) ** 2
                   - p.P_fe * (V ** 2)) / (p.J_eq * max(w, 5.0))
        w = max(w, 1.0)
        if k % 10 == 0:
            out.append((t, f, V, code, int(excited), jet))
    return np.array(out), os_t


def run_transients():
    res = {}
    rej = lambda t: 4500.0 if t < 2.0 else 500.0
    tr_elc, _, _ = transient(8.0, rej)
    tr_bal, _, trip_b = transient(8.0, rej, mode='ballast')
    idx = np.where(np.abs(tr_elc[:, 1] - 60) > 0.5)[0]
    above66 = tr_bal[:, 1] > 66
    res['S1'] = dict(elc_fmax=float(tr_elc[:, 1].max()),
                     elc_settle_s=float(tr_elc[idx[-1], 0] - 2.0) if len(idx) else 0.0,
                     elc_vmax=float(tr_elc[:, 2].max()),
                     ballast_t_reach66=float(tr_bal[np.argmax(above66), 0] - 2.0),
                     ballast_consumer_trip=(trip_b[1], trip_b[0] - 2.0) if trip_b else None,
                     ballast_fmax_8s=float(tr_bal[:, 1].max()))
    np.save('s1_elc.npy', tr_elc); np.save('s1_bal.npy', tr_bal)
    s2 = {}
    for tag, spec, ff in (('soft_loaded', L.MILL_SOFT, False), ('dol_loaded', L.MILL_DOL_LOADED, False),
                          ('dol_unloaded', L.MILL, False), ('dol_unloaded_ff', L.MILL, True),
                          ('dol_unloaded_dry', L.MILL, False), ('dol_unloaded_ff_dry', L.MILL, True)):
        dry = tag.endswith('_dry')
        Pl = 1000.0 if dry else 2000.0
        tr, _, trip = transient(6.0, lambda t, Pl=Pl: Pl, motor_spec=spec, motor_on_t=1.0, ff=ff,
                                q_scale=0.6 if dry else 1.0)
        np.save(f's2_{tag}.npy', tr)
        below = tr[:, 2] < 0.75
        s2[tag] = dict(fmin=float(tr[:, 1].min()), vmin=float(tr[:, 2].min()),
                       t_below_075=float(below.sum() * 1e-3), trip=trip)
    res['S2'] = s2
    s5 = {}
    for tag, kw in (('no_failsafe', dict(wd_timeout=None)),
                    ('watchdog', dict(wd_timeout=0.3)),
                    ('os_relay_only', dict(wd_timeout=None, os_relay=(64.0, 0.2, 1.5)))):
        tr, ost, trip = transient(10.0, rej, freeze_t=1.0, **kw)
        np.save(f's5_{tag}.npy', tr)
        s5[tag] = dict(fmax=float(tr[:, 1].max()), f_end=float(tr[-1, 1]),
                       vmax=float(tr[:, 2].max()), os_trip_t=ost, consumer_trip=trip)
    res['S5'] = s5
    s6 = {}
    for d in ('v02', 'armed'):
        tr, ost = black_start(d)
        np.save(f's6_{d}.npy', tr)
        exc = np.where(tr[:, 4] > 0)[0]
        s6[d] = dict(excited_at=float(tr[exc[0], 0]) if len(exc) else None,
                     fmax=float(tr[:, 1].max()), f_end=float(tr[-1, 1]), V_end=float(tr[-1, 2]),
                     os_trip_t=ost)
    res['S6'] = s6
    return res


if __name__ == '__main__':
    import multiprocessing as mp
    CASES = [(f'{s}_q{q}', (s, q), {}) for q in (1.0, 0.6) for s in ('classic', 'ufls', 'dsm')]
    CASES += [('dsm_q0.6_window', ('dsm', 0.6), dict(mill_window=(10.0, 16.0))),
              ('dsm_q1.0_pfc', ('dsm', 1.0), dict(pfc=0.95)),
              ('dsm_q0.6_pfc', ('dsm', 0.6), dict(pfc=0.95)),
              ('classic_q1.0_pfc', ('classic', 1.0), dict(pfc=0.95)),
              ('ufls_q1.0_pfc', ('ufls', 1.0), dict(pfc=0.95))]
    with mp.Pool(4) as pool:
        asyncs = [pool.apply_async(daily, a, k) for _, a, k in CASES]
        tr_res = run_transients()
        outs = [a.get() for a in asyncs]
    results = dict(tr_res)
    for (key, _, _), (res, tr) in zip(CASES, outs):
        results[key] = res
        np.save(f'trace_{key}.npy', tr)
    json.dump(results, open('results.json', 'w'), indent=1, default=str)
    for k, v in results.items():
        print(k, json.dumps(v, default=str))
