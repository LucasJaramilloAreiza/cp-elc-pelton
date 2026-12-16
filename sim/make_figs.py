"""Paper figures (v0.3) from saved simulation data."""
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

plt.rcParams.update({'font.size': 7.5, 'font.family': 'serif', 'axes.linewidth': 0.6,
                     'lines.linewidth': 0.9, 'legend.fontsize': 6.3, 'legend.frameon': False,
                     'axes.spines.top': False, 'axes.spines.right': False})
W, W2 = 3.45, 7.16
C1, C2, C3, C4 = '#1f4e79', '#c0504d', '#7f7f7f', '#e69f00'
OUT = '../paper/figs/'

# ---- Fig. transients: S1, S2, S5 --------------------------------------------
fig, ax = plt.subplots(1, 4, figsize=(W2, 1.75))
e, b = np.load('s1_elc.npy'), np.load('s1_bal.npy')
ax[0].plot(b[:, 0], b[:, 1], color=C2, label='fixed ballast')
ax[0].plot(e[:, 0], e[:, 1], color=C1, label='PI-ELC, 5-stage bank')
ax[0].axhline(66, color=C3, ls=':', lw=0.6); ax[0].text(4.3, 68, 'OF 66 Hz', fontsize=6, color=C3)
ax[0].set(xlim=(0, 6), ylim=(55, 120), xlabel='time [s]', ylabel='frequency [Hz]')
ax[0].set_title('(a) S1: 4.5$\\rightarrow$0.5 kW load rejection', fontsize=7)
ax[0].legend(loc='upper left')
for tag, c, lab in (('dol_loaded', C2, 'DOL, loaded'), ('dol_unloaded', C1, 'DOL, unloaded'),
                    ('soft_loaded', C4, 'soft start, loaded')):
    x = np.load(f's2_{tag}.npy')
    ax[1].plot(x[:, 0], x[:, 2], color=c, label=lab)
ax[1].axhline(0.75, color=C3, ls=':', lw=0.6); ax[1].text(4.6, 0.725, 'UV 0.75', fontsize=6, color=C3)
ax[1].set(xlim=(0, 6), ylim=(0.45, 1.08), xlabel='time [s]', ylabel='terminal voltage [pu]')
ax[1].set_title('(b) S2: 1.5 kW mill start', fontsize=7)
ax[1].legend(loc='lower right', handlelength=1.0, fontsize=5.6)
for tag, c, lab in (('no_failsafe', C2, 'no fail-safe'), ('os_relay_only', C4, 'OS relay + deflector'),
                    ('watchdog', C1, 'watchdog $\\rightarrow$ full dump')):
    x = np.load(f's5_{tag}.npy')
    ax[2].plot(x[:, 0], x[:, 1], color=c, label=lab)
ax[2].axvline(1.0, color=C3, ls=':', lw=0.6); ax[2].text(1.1, 112, 'ESP32\nhangs', fontsize=6, color=C3)
ax[2].set(xlim=(0, 10), ylim=(0, 125), xlabel='time [s]')
ax[2].set_title('(c) S5: ESP32 hang + rejection', fontsize=7)
ax[2].legend(loc='lower left', fontsize=5.6, bbox_to_anchor=(0.0, -0.03), handlelength=1.2)
for tag, c, lab in (('v02', C2, 'NC dump at boot'), ('armed', C1, 'armed WD + soft-loading')):
    x = np.load(f's6_{tag}.npy')
    ax[3].plot(x[:, 0], x[:, 1], color=c, label=lab)
ax[3].axhline(64, color=C3, ls=':', lw=0.6); ax[3].text(40, 66, 'OS 64 Hz', fontsize=6, color=C3)
ax[3].set(xlim=(0, 60), ylim=(0, 75), xlabel='time [s]')
ax[3].set_title('(d) S6: black start', fontsize=7)
ax[3].legend(loc='lower right', fontsize=5.6, handlelength=1.2)
fig.tight_layout(pad=0.3)
fig.savefig(OUT + 'fig_transients.pdf')

# ---- Fig. daily (dry season) -------------------------------------------------------
fig, ax = plt.subplots(2, 1, figsize=(W, 2.2), sharex=True)
r = json.load(open('results.json'))
sty = (('classic', C2, 'conventional'), ('ufls', C4, 'static UFLS'), ('dsm', C1, 'proposed CP-ELC'))
for sch, c, lab in sty:
    x = np.load(f'trace_{sch}_q0.6.npy')
    ax[0].plot(x[:, 0] / 3600, x[:, 2] / 1e3, color=c, lw=0.6, label=lab)
    ax[1].step(x[:, 0] / 3600, x[:, 9] * x[:, 5] + (0.06 if sch == 'ufls' else 0), color=c, lw=0.8, where='post')
pav = r['dsm_q0.6']['P_avail'] / 1e3
ax[0].axhline(pav, color=C3, ls='--', lw=0.6)
ax[0].text(6.5, pav + 0.12, f'available {pav:.1f} kW', fontsize=6, color=C3)
ax[0].set(ylabel='consumer power [kW]', ylim=(0, 4.9))
ax[0].legend(loc='upper left', ncol=3, bbox_to_anchor=(0.0, 1.03), handlelength=1.2, columnspacing=0.8)
ax[0].set_title('(a) dry season: consumer power', fontsize=7, loc='left', pad=8)
ax[1].set(ylabel='feeders on', yticks=[0, 1, 2, 3], ylim=(-0.2, 3.5), xlabel='hour of day',
          xlim=(0, 24), xticks=range(0, 25, 3))
ax[1].set_title('(b) residential feeders energized', fontsize=7, loc='left')
fig.tight_layout(pad=0.3)
fig.savefig(OUT + 'fig_daily.pdf')

# ---- Fig. thermal ------------------------------------------------------------------
tr = np.load('thermal.npy')
th = json.load(open('thermal_results.json'))['nominal']
fig, ax = plt.subplots(2, 1, figsize=(W, 2.1), sharex=True)
ax[0].plot(tr[:, 0], tr[:, 1], color=C2, lw=0.5, label='winding (true, hidden)')
ax[0].plot(tr[:, 0], tr[:, 3], color=C1, lw=0.5, ls='--', label='winding (twin, nominal $R_{wh}$)')
ax[0].plot(tr[:, 0], tr[:, 2], color=C3, lw=0.5, label='housing (measured)')
ax[0].axhline(110, color='k', ls=':', lw=0.6)
ax[0].set(ylabel='temperature [$^\\circ$C]', ylim=(40, 135))
ax[0].legend(loc='upper left', ncol=2)
ax[1].plot(tr[:, 0], tr[:, 5] * 1e3, color=C2, label='$R_{ha}$ true')
ax[1].plot(tr[:, 0], tr[:, 4] * 1e3, color=C1, ls='--', label='$R_{ha}$ EKF')
ax[1].axhline(th['R_crit'] * 1e3, color='k', ls=':', lw=0.6)
ax[1].axvline(th['day_alarm'], color=C4, lw=0.8)
ax[1].text(th['day_alarm'] + 0.3, 52, 'maintenance\nalarm', fontsize=6, color=C4)
ax[1].set(ylabel='$R_{ha}$ [mK/W]', xlabel='day', xlim=(0, 30))
ax[1].legend(loc='upper left')
fig.tight_layout(pad=0.3)
fig.savefig(OUT + 'fig_thermal.pdf')
print('figures written')
