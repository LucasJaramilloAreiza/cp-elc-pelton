"""
Plant model v0.2: needle-less Pelton turbine + HTD belt + ST-5 single-phase
salient-pole alternator with HARMONIC (third-harmonic winding) self-excitation,
no electronic AVR + 5-stage binary-weighted resistive dump bank + loads as
admittances (resistive loads, single-phase induction motors with start current
and power factor).

Datasheet facts used (ST series manual): 5 kW, 230 V (series) / 21.8 A,
4 poles, rated PF = 1, harmonic self-excitation without separate regulator,
stator insulation class E, rotor class B, IP21, slip rings + brushes.
Everything marked [ASSUMED] must be replaced with measured / design data.
"""
import math
from dataclasses import dataclass

RHO, G = 1000.0, 9.81


@dataclass
class PlantParams:
    # --- Hydraulics ---------------------------------------------------------
    H: float = 45.0           # net head [m]                          [ASSUMED]
    Q: float = 0.0165         # design flow, fixed nozzle [m3/s]      [ASSUMED]
    q_scale: float = 1.0      # 0.6 = dry-season nozzle insert        [ASSUMED]
    Cv: float = 0.97          # nozzle velocity coefficient           [ASSUMED]
    k_bucket: float = 0.80    # bucket relative-velocity factor k     [ASSUMED]
    D_runner: float = 0.362   # Pelton pitch diameter [m]             [ASSUMED]
    b_turb: float = 0.010     # bearing viscous friction b [N m s]    [ASSUMED]
    # --- Transmission (design: 72T turbine / 28T generator) ----------------
    N_belt: float = 72.0 / 28.0
    eta_belt: float = 0.96    #                                        [ASSUMED]
    # --- ST-5 alternator -----------------------------------------------------
    S_b: float = 5000.0       # base power = rating [VA] (PF 1)
    V_n: float = 230.0
    I_n: float = 21.8
    poles: int = 4
    f_n: float = 60.0
    R_a: float = 0.10         # armature resistance [pu] -> 500 W Cu @ rated [ASSUMED]
    X_s: float = 0.35         # effective reactance at 60 Hz [pu]     [ASSUMED]
    beta: float = 1.5         # EMF ~ f^beta (harmonic excitation)    [ASSUMED]
    E_max: float = 1.35       # saturation limit of EMF [pu]          [ASSUMED]
    P_fe: float = 150.0       # iron loss, heats the housing [W]      [ASSUMED]
    P_fw: float = 150.0       # friction+windage+brushes [W]          [ASSUMED]
    J_eq: float = 0.25        # inertia at generator shaft [kg m2]    [ASSUMED]
    # --- Dump bank: 5 binary stages, zero-cross SSRs -------------------------
    P_dump_max: float = 6000.0  # at V_n [W]                          [ASSUMED]
    n_stages: int = 5
    kappa_scale: float = 1.0  # sensitivity studies only

    def __post_init__(self):
        # compounding factor of harmonic excitation chosen so that V = 1 pu at
        # no load and at rated resistive load (flat regulation, as per manual)
        self.kappa = (abs(complex(1 + self.R_a, self.X_s)) - 1.0) * self.kappa_scale

    @property
    def v_jet(self):
        return self.Cv * math.sqrt(2 * G * self.H)

    @property
    def w_n(self):
        return 2 * math.pi * self.f_n / (self.poles / 2)

    @property
    def P0(self):
        return self.P_fe + self.P_fw

    @property
    def lsb(self):
        return self.P_dump_max / (2 ** self.n_stages - 1)


def turbine_torque_gen_side(p, w_g, q_scale=None, gate=1.0):
    """gate in [0,1]: intake/penstock valve during black start; it scales the
    jet velocity (head at the nozzle) and, with a fixed nozzle, the flow."""
    qs = p.q_scale if q_scale is None else q_scale
    w_t = w_g / p.N_belt
    r = p.D_runner / 2
    vj = p.v_jet * gate
    T_t = RHO * p.Q * qs * gate * r * (vj - w_t * r) * (1 + p.k_bucket) - p.b_turb * w_t
    return p.eta_belt * max(T_t, -50.0) / p.N_belt


def freq_from_speed(p, w_g):
    return w_g * (p.poles / 2) / (2 * math.pi)


def emf(p, f, I):
    return min(p.E_max, (1.0 + p.kappa * I) * (max(f, 1.0) / p.f_n) ** p.beta)


def solve_terminal(p, f, Y, I_guess=0.5, iters=3):
    """Terminal voltage magnitude [pu] and current [pu] for total load
    admittance Y (complex, pu, Y = G - jB)."""
    Z = complex(p.R_a, p.X_s * f / p.f_n)
    I = I_guess
    absY = abs(Y)
    den = abs(1 + Z * Y)
    V = 0.0
    for _ in range(iters):
        V = emf(p, f, I) / den
        I = V * absY
    return V, I


def available_power(p, q_scale=None):
    """Electrical power delivered at f_n with resistive load (V ~ 1 pu) [W]."""
    Pm = turbine_torque_gen_side(p, p.w_n, q_scale) * p.w_n
    # Pm = Pe + P0 + Ra*(Pe/Sb)^2*Sb   (I ~ Pe/Sb at V = 1, PF = 1)
    a, b, c = p.R_a / p.S_b, 1.0, p.P0 - Pm
    return (-b + math.sqrt(b * b - 4 * a * c)) / (2 * a)


def motor_admittance(p, P_W, pf, start=False, k_st=5.0, pf_st=0.5):
    """Single-phase induction motor as constant admittance [pu].
    Running: P_W input at PF pf. Starting (locked rotor): k_st x rated current
    at pf_st."""
    if not start:
        return (P_W / p.S_b) * complex(1.0, -math.tan(math.acos(pf)))
    I_m = P_W / (p.V_n * pf)
    I_st = k_st * I_m / p.I_n
    return I_st * complex(pf_st, -math.sqrt(1 - pf_st ** 2))


if __name__ == '__main__':
    for qs in (1.0, 0.6):
        p = PlantParams(q_scale=qs)
        print(f"q={qs}: P_hyd={RHO*G*p.Q*qs*p.H/1e3:.2f} kW, P_e={available_power(p)/1e3:.2f} kW")
    p = PlantParams()
    print('kappa', p.kappa, 'LSB', p.lsb)
    lo, hi = p.w_n, 6 * p.w_n
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if turbine_torque_gen_side(p, mid) * mid - p.P_fw > 0 else (lo, mid)
    print(f"runaway ~ {freq_from_speed(p, lo):.1f} Hz ({lo/p.w_n:.2f} x rated)")
    for name, P, pf, k, pfs in (('mill DOL', 1500, .8, 5, .5), ('mill soft', 1500, .8, 3, .6),
                                ('pump DOL', 750, .75, 5, .5)):
        Y = 0.4 + motor_admittance(p, P, pf, True, k, pfs)
        V, I = solve_terminal(p, 60, Y, iters=20)
        print(f'{name}: V_start={V:.3f} pu, I={I:.2f} pu, P_start={V*V*Y.real*p.S_b:.0f} W')
