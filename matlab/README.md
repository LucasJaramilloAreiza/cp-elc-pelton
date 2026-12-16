# Puerto MATLAB (v0.3)

Corre en MATLAB R2019b+ o GNU Octave 6+ (verificado con Octave 8.4).

- `run_transients.m`: S1, S2 (DOL cargado, DOL en vacío, arrancador suave) y S5.
- `run_daily(scheme, q_scale, h0, h1, pfc)`: 24 h con la regla de admisión v0.3 (descarga incluida, prealimentación, límite de corriente, curva UV, bloqueo progresivo), relé OV y UFLS con restauración escalonada y bloqueo.
- `run_all_daily.m`: 3 esquemas × 2 épocas + DSM con corrección de FP.

Limitaciones: el relé del consumidor en transitorios y el arranque en negro (S6) solo están en Python. El ruido aleatorio difiere del de Python, así que las cifras diarias no son idénticas.
Chequeo hecho: `run_daily('dsm',1.0,7,9)` rechaza ambos motores por corriente (I_max 1.006 pu), igual que Python.
