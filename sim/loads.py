"""
Synthetic 24-h demand of the vereda (1-min resolution). [ASSUMED]
Shapes follow typical Colombian rural (ZNI) residential curves: low night base,
morning shoulder, evening peak 18-21 h. Replace with UPME/IPSE data or surveys.
"""
import numpy as np

N_HOMES = 25                     # [ASSUMED]
MIN = 1440


def residential_total(rng):
    h = np.arange(MIN) / 60.0
    p = np.full(MIN, 500.0)
    p[(h >= 5) & (h < 7)] = 1400
    p[(h >= 7) & (h < 17)] = 800
    p[(h >= 17) & (h < 18)] = 1800
    p[(h >= 18) & (h < 21)] = 3000
    p[(h >= 21) & (h < 23)] = 1600
    p[(h >= 23)] = 800
    # smooth ramps + noise
    k = np.ones(15) / 15
    p = np.convolve(np.r_[p[-7:], p, p[:7]], k, mode='same')[7:-7]
    p = p * (1 + 0.05 * rng.standard_normal(MIN))
    return np.clip(p, 100, None)


def critical(rng):
    h = np.arange(MIN) / 60.0
    p = np.full(MIN, 150.0)                       # health post + telecom
    p[(h >= 7) & (h < 13)] += 400                 # rural school
    return p


def build_profiles(seed=7):
    rng = np.random.default_rng(seed)
    res = residential_total(rng)
    shares = {'feeder_A': 0.36, 'feeder_B': 0.33, 'feeder_C': 0.31}
    prof = {k: res * s for k, s in shares.items()}
    prof['critical'] = critical(rng)
    return prof


# Deferrable loads (single-phase induction motors) [ASSUMED]
# I_st is given as a multiple of the MOTOR rated current I_n,m.
# Mill: capacitor-start motor, direct-on-line, started UNLOADED (hopper closed,
# feed opened after run-up) -> short acceleration time.
MILL = dict(P=1500.0, pf=0.80, k_st=5.0, pf_st=0.50, t_acc=0.5)
MILL_SOFT = dict(P=1500.0, pf=0.80, k_st=3.0, pf_st=0.60, t_acc=1.5)   # phase-angle soft starter, loaded
MILL_DOL_LOADED = dict(MILL, t_acc=1.5)
PUMP = dict(P=750.0, pf=0.75, k_st=5.0, pf_st=0.50, t_acc=0.6, hours=4.0)
MILL_JOBS = [(7.5, 40), (12.0, 30), (18.5, 45)]      # (request hour, minutes)
PUMP_TIMER_CLASSIC = (16.0, 20.0)                     # uncoordinated timer
