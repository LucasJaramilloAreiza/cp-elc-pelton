# Simulación ELC ciberfísico (v0.4): borrador ICPS 2027

**Todo usa parámetros SUPUESTOS** (marcados con `[ASSUMED]`). Los resultados son preliminares de software-in-the-loop (SIL). No son PIL ni mediciones.

## Cambios en v0.4 (tercera revisión de Lucas)
- Arranque de motores: ΔP = cambio de potencia en bornes + cambio de pérdidas en el cobre R_a(I_st² − I_0²), con los promedios previos al evento. Se rechaza el arranque si la descarga no alcanza a cubrir ΔP + reserva.
- Prealimentación sostenida: abre ΔP + reserva de descarga y la mantiene 1.5·t_acc/V² (se libera si f > 60.5 Hz). Ahora sí se activa (S2 húmedo: f_min 59.45 → 59.84 Hz).
- Tras un arranque fallido, la potencia de arranque prevista de ese motor sube 25 % (Xs −25 %: de 5 disparos a 1).
- Casos nuevos: convencional y UFLS con condensadores en época húmeda; S2 en época seca.
- Gemelo térmico: R_a = 0.10 pu referida a 95 °C (R_a20 = 0.077 pu); ambiente diario 18–30 °C.

## Cambios en v0.3 (revisión de Lucas sobre v0.2)
- Admisión de motores (`controller.py`, `simulate.py:make_predictor`):
  - la predicción del arranque incluye la descarga conectada;
  - prealimentación sobre el integrador si el arranque pide más P de la generada;
  - límite de corriente del estator con el motor en marcha (la ELC mantiene P, el motor agrega Q y baja V): |I| ≤ 1.05 pu, usando la P promedio medida;
  - curva del relé UV: V_pred ≥ 0.65 y t_acc/V² ≤ 0.6·2 s;
  - bloqueo progresivo (30 min × 2^(n−1)) si hay disparo o deslastre en los 10 s siguientes a una admisión;
  - sin admisiones durante los primeros 120 s tras el arranque.
- Molino DOL arrancado en vacío (t_acc 0.5 s); notación I_n,m para el motor.
- Variante con condensadores de corrección de FP (`pfc=0.95`) y ventana de uso productivo del molino (`mill_window`).
- Relé del consumidor con OV 1.15 pu / 50 ms. UFLS estático con restauración escalonada y bloqueo tras 2 operaciones en 30 min.
- S6 arranque en negro: diseño v0.2 (contactor NC conectado al arrancar) frente a watchdog armado tras el primer latido + soft-loading.
- Métricas: disponibilidad por tiempo y energía no servida (ENS) a tensión nominal; balance E_gen = E_cons + E_dump.
- Gemelo térmico con R_a(T) en la planta y casos de error en R_a, P_fe y R_wh.
- `sensitivity.py`: Xs ±25 %, κ ±20 %, J ±25 %, Q ±25 % con el modelo del controlador fijo en los valores nominales.

## Cómo correr
```bash
pip install numpy scipy matplotlib
cd sim
python3 plant.py          # chequeo rápido
python3 simulate.py       # S1, S2, S5, S6 y 9 casos de 24 h: unos 6 min con 4 núcleos -> results.json
python3 sensitivity.py    # punto 7: unos 6 min -> sensitivity.json
python3 thermal_twin.py   # S4 y casos de error -> thermal_results.json
python3 make_figs.py      # figuras en ../figs
cd .. && latexmk -pdf main.tex
```
La versión MATLAB está en `../matlab` y el núcleo C++ y el benchmark del ESP32 en `../firmware`.
