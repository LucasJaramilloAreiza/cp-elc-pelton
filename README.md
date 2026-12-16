# CP-ELC: cyber-physical electronic load controller for needle-less Pelton micro-hydro

Code for the work-in-progress paper *"Work in Progress: A Low-Cost Cyber-Physical Electronic Load Controller with Edge Demand Management for Needle-less Pelton Micro-Hydro"* (IEEE ICPS 2027, Lisbon), EPICS in IEEE project "Bocatoma Veredal" (Yarumal, Antioquia, Colombia).

Author: Lucas Jaramillo Areiza, Universidad Distrital Francisco José de Caldas.

> **All parameters are assumed** (marked `[ASSUMED]` / `[A]`) until design data of the plant are available. Results are software-in-the-loop simulations, not measurements.

## Contents
| Folder | What |
|---|---|
| `sim/` | Python plant model (needle-less Pelton, harmonic-excited ST-5 alternator, binary dump bank), controller (PI-ELC, demand manager, static UFLS, protection), 24-h and transient scenarios, sensitivity study, thermal digital twin, figures |
| `matlab/` | MATLAB / GNU Octave port of the plant and controller |
| `firmware/` | Portable C++ controller core (`elc_core.h`), host test against Python vectors, ESP32 timing benchmark (`elc_bench/`, FreeRTOS, two cores), PIL skeleton |
| `paper/` | LaTeX source (WiP 4-page version and a 6-page regular version) |

## Quick start
```bash
pip install numpy scipy matplotlib
cd sim
python3 simulate.py       # transients S1, S2, S5, S6 and 24-h cases -> results.json
python3 sensitivity.py    # plant-model mismatch study -> sensitivity.json
python3 thermal_twin.py   # thermal twin -> thermal_results.json
python3 make_figs.py      # figures in ../paper/figs (edit OUT if needed)
```
See the README in each folder for details (in Spanish).
