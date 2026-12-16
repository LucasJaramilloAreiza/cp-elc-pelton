"""Sensitivity of the DSM admission rule to plant/model mismatch (point 7).
The controller model keeps the NOMINAL parameters; the simulated plant uses
X_s, kappa, J_eq and Q changed by the factors below.
Outputs sensitivity.json: per variant, (a) S2 transient (DOL mill started
unloaded, 2 kW load, wet season): simulated V_min vs. V predicted by the
nominal model; (b) dry-season 24-h DSM run."""
import json
import multiprocessing as mp
import numpy as np
import loads as L
from plant import PlantParams, solve_terminal, motor_admittance
from simulate import daily, transient

VARIANTS = [('nominal', {}, 1.0),
            ('Xs-25', dict(X_s=0.35 * 0.75), 1.0), ('Xs+25', dict(X_s=0.35 * 1.25), 1.0),
            ('kappa-20', dict(kappa_scale=0.8), 1.0), ('kappa+20', dict(kappa_scale=1.2), 1.0),
            ('J-25', dict(J_eq=0.25 * 0.75), 1.0), ('J+25', dict(J_eq=0.25 * 1.25), 1.0),
            ('Q-25', {}, 0.75), ('Q+25', {}, 1.25)]
Q_DRY = 0.6


def predicted_vmin(load_W=2000.0):
    p = PlantParams()
    Yst = motor_admittance(p, L.MILL['P'], L.MILL['pf'], True, L.MILL['k_st'], L.MILL['pf_st'])
    from plant import available_power
    Yd = (available_power(p) - load_W) / p.S_b
    V, _ = solve_terminal(p, p.f_n, load_W / p.S_b + Yd + Yst, 1.0, 8)
    return V


def s2(args):
    name, ov, qf = args
    tr, _, trip = transient(6.0, lambda t: 2000.0, motor_spec=L.MILL, motor_on_t=1.0,
                            overrides=ov, q_scale=qf)
    return name, dict(vmin=float(tr[:, 2].min()), fmin=float(tr[:, 1].min()),
                      t_below_075=float((tr[:, 2] < 0.75).sum() * 1e-3), trip=trip)


def day(args):
    name, ov, qf = args
    r, _ = daily('dsm', Q_DRY * qf, overrides=ov)
    keep = ('trips', 'ENS_pct_res', 'ENS_pct_crit', 'res_time_avail', 'mill_done_pct', 'pump_h',
            'motor_failed_starts', 'v_min_supplied', 'f_min_supplied', 'I_max_1min', 'dsm_refused',
            'P_avail')
    return name, {k: r[k] for k in keep}


if __name__ == '__main__':
    with mp.Pool(4) as pool:
        d = pool.map_async(day, VARIANTS)
        s = pool.map(s2, VARIANTS)
        d = d.get()
    out = dict(v_pred_nominal_model=predicted_vmin(), s2=dict(s), daily=dict(d))
    json.dump(out, open('sensitivity.json', 'w'), indent=1, default=str)
    print(json.dumps(out, indent=1, default=str))
