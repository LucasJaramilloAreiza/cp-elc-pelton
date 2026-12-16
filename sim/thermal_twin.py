"""
Lightweight thermal digital twin of the ST-5 alternator (2-node model) with an
extended Kalman filter that estimates the hidden winding temperature and the
housing-to-ambient thermal resistance R_ha (cooling degradation indicator),
using only housing temperature, ambient temperature and electrical power
(all cheap ESP32 sensors: 2x DS18B20 + voltage/current).

Key physical fact exploited: with an ELC the alternator is always at (almost)
constant electrical load P_e ~ P_avail, so losses are well known and R_ha is
observable from the housing temperature.

PRELIMINARY - all parameters [ASSUMED]. 30-day synthetic scenario with a slow
cooling degradation (dust / clogged fan guard) starting on day 8.
"""
import json
import numpy as np

DAY = 86400.0


def ambient(t):
    """Daily ambient between 18 and 30 degC (min at 5 h, max at 14 h) [ASSUMED]."""
    h = (t % DAY) / 3600.0
    return 24.0 - 6.0 * np.cos(2 * np.pi * (h - 2.0) / 24.0)


def rha_true(t):
    d = t / DAY
    if d < 8:
        return 0.050
    return 0.050 + (0.085 - 0.050) * min((d - 8) / 22.0, 1.0)


# Copper loss uses the MEASURED generator current (metering chip) and a
# temperature-dependent resistance R(T) = R20 (1 + 0.00393 (T - 20)) in the
# "true" plant. R20 is chosen so that P_cu = 500 W at rated current and 95 degC.
ALPHA = 0.00393
RCU20 = 500.0 / (1 + ALPHA * 75.0)          # W per pu^2 at 20 degC
TRUE = dict(Cw=9000.0, Ch=30000.0, Rwh=0.070, Rcu20=RCU20, P_fe=150.0)
MODEL = dict(Cw=8100.0, Ch=27000.0, Rwh=0.070, Rcu20=RCU20, P_fe=150.0)
# Windage/friction losses are carried away by the fan air and are assumed not
# to heat the housing node. ST-5 stator insulation: class E per manual (confirm
# on the nameplate; class B would raise the limit by 10 K).
T_LIMIT = 110.0      # winding alarm [degC] (class E 120 minus 10 K margin) [ASSUMED]
TA_MAX = 30.0


def current_profile(t, rng):
    """ELC keeps P ~ constant; motors add reactive current a few hours a day."""
    h = (t % DAY) / 3600.0
    base = 1.0 + 0.01 * abs(rng.standard_normal())
    if 7.5 <= h < 8.5 or 12 <= h < 12.5 or 1 <= h < 5:
        base += 0.04
    return base


def run(days=30, dt=60.0, seed=3, rwh=1.0, rcu=1.0, pfe=1.0, cap=0.9, r_of_T=True, log=None):
    """rwh, rcu, pfe, cap: model/true ratios of the twin parameters.
    r_of_T: twin uses R(T_w estimate) (True) or a constant hot resistance."""
    rng = np.random.default_rng(seed)
    n = int(days * DAY / dt)
    Tw, Th = 60.0, 50.0
    x = np.array([50.0, 50.0, 1 / 0.05])
    P = np.diag([100.0, 4.0, 25.0])
    Qn = np.diag([0.05, 0.01, 1e-3])
    Rm = 0.3 ** 2
    m = dict(Rwh=TRUE['Rwh'] * rwh, Rcu20=TRUE['Rcu20'] * rcu, P_fe=TRUE['P_fe'] * pfe,
             Cw=TRUE['Cw'] * cap, Ch=TRUE['Ch'] * cap)
    out = []
    for k in range(n):
        t = k * dt
        Ta = ambient(t)
        I = current_profile(t, rng)
        I_meas = I * (1 + 0.01 * rng.standard_normal())
        Pcu = TRUE['Rcu20'] * (1 + ALPHA * (Tw - 20)) * I * I
        Rha = rha_true(t)
        dTw = (Pcu - (Tw - Th) / TRUE['Rwh']) / TRUE['Cw']
        dTh = (TRUE['P_fe'] + (Tw - Th) / TRUE['Rwh'] - (Th - Ta) / Rha) / TRUE['Ch']
        Tw += dt * dTw
        Th += dt * dTh
        Th_meas = Th + 0.3 * rng.standard_normal()
        Ta_meas = Ta + 0.3 * rng.standard_normal()
        if log is not None:
            log.append((I_meas, Ta_meas, Th_meas))
        tw, th, g = x
        R_m = m['Rcu20'] * ((1 + ALPHA * (tw - 20)) if r_of_T else (1 + ALPHA * 75.0))
        Pcu_m = R_m * I_meas * I_meas
        dP_dtw = m['Rcu20'] * ALPHA * I_meas * I_meas if r_of_T else 0.0
        f1 = tw + dt * (Pcu_m - (tw - th) / m['Rwh']) / m['Cw']
        f2 = th + dt * (m['P_fe'] + (tw - th) / m['Rwh'] - g * (th - Ta_meas)) / m['Ch']
        x = np.array([f1, f2, g])
        a = dt / (m['Rwh'] * m['Cw'])
        b = dt / (m['Rwh'] * m['Ch'])
        F = np.array([[1 - a + dt * dP_dtw / m['Cw'], a, 0.0],
                      [b, 1 - b - dt * g / m['Ch'], -dt * (th - Ta_meas) / m['Ch']],
                      [0.0, 0.0, 1.0]])
        P = F @ P @ F.T + Qn
        H = np.array([0.0, 1.0, 0.0])
        S = H @ P @ H + Rm
        K = P @ H / S
        x = x + K * (Th_meas - x[1])
        P = (np.eye(3) - np.outer(K, H)) @ P
        if k % 10 == 0:
            out.append((t / DAY, Tw, Th, x[0], 1 / x[2], Rha, Ta))
    return np.array(out), m


def r_crit(m, r_of_T=True, I=1.0):
    """R_ha at which the steady-state winding temperature at TA_MAX reaches T_LIMIT."""
    R = m['Rcu20'] * ((1 + ALPHA * (T_LIMIT - 20)) if r_of_T else (1 + ALPHA * 75.0))
    Pcu = R * I * I
    return (T_LIMIT - TA_MAX - Pcu * m['Rwh']) / (Pcu + m['P_fe'])


def forecast(tr, Rc, window_days=3.0):
    res = []
    d_all, r_all = tr[:, 0], tr[:, 4]
    for d_now in np.arange(window_days, d_all[-1], 0.25):
        sel = (d_all > d_now - window_days) & (d_all <= d_now)
        A = np.vstack([d_all[sel], np.ones(sel.sum())]).T
        slope, icpt = np.linalg.lstsq(A, r_all[sel], rcond=None)[0]
        r_now = slope * d_now + icpt
        if r_now >= Rc:
            eta = d_now
        elif slope > 2e-4:
            eta = (Rc - icpt) / slope
        else:
            eta = np.nan
        res.append((d_now, r_now, eta))
    return np.array(res)


def evaluate(label, **kw):
    tr, m = run(**kw)
    Rc = r_crit(m, kw.get('r_of_T', True))
    fc = forecast(tr, Rc)
    idx = np.where(tr[:, 1] > T_LIMIT)[0]
    d_cross = float(tr[idx[0], 0]) if len(idx) else None
    alarm = [r for r in fc if not np.isnan(r[2]) and r[2] - r[0] <= 7.0]
    d_alarm = float(alarm[0][0]) if alarm else None
    after = tr[:, 0] > 2
    e = tr[after, 3] - tr[after, 1]
    eR = (tr[after, 4] - tr[after, 5]) / tr[after, 5]
    return tr, fc, dict(case=label, R_crit=Rc, day_true_overtemp=d_cross, day_alarm=d_alarm,
                        lead_days=(d_cross - d_alarm) if (d_cross and d_alarm) else None,
                        Tw_bias=float(e.mean()), Tw_mae=float(np.abs(e).mean()),
                        Rha_bias_pct=float(100 * eR.mean()),
                        Rha_mape=float(100 * np.abs(eR).mean()))


CASES = [('nominal', dict()),
         ('R const (no R(T))', dict(r_of_T=False)),
         ('R_a -20%', dict(rcu=0.8)), ('R_a +20%', dict(rcu=1.2)),
         ('P_fe -20%', dict(pfe=0.8)), ('P_fe +20%', dict(pfe=1.2)),
         ('R_wh -30%', dict(rwh=0.7)), ('R_wh -15%', dict(rwh=0.85)),
         ('R_wh +15%', dict(rwh=1.15)), ('R_wh +30%', dict(rwh=1.3))]

if __name__ == '__main__':
    tr, fc, res = evaluate('nominal')
    np.save('thermal.npy', tr)
    np.save('thermal_fc.npy', fc)
    out = dict(nominal=res, cases=[evaluate(lab, **kw)[2] for lab, kw in CASES])
    for c in out['cases']:
        print({k: (round(v, 2) if isinstance(v, float) else v) for k, v in c.items()})
    json.dump(out, open('thermal_results.json', 'w'), indent=1)
