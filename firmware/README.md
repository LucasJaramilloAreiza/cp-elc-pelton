# Firmware (v0.4)

- `elc_core.h`: núcleo C++ portable (PI + sigma-delta, modelo de Thevenin, gestor de demanda v0.3, EKF térmico con R(T)). Es la misma lógica de `sim/controller.py`.
- `test_core.cpp`: prueba en el PC contra vectores de Python (`export_test_vectors.py`).
  `g++ -std=c++17 -O2 -o test_core test_core.cpp && ./test_core`
  Resultado actual: PI ±1 LSB (44 de 5000 códigos, redondeo float32), EKF ΔR_ha máx. 0.043 %.
- `elc_bench/elc_bench.ino`: **para correr en el ESP32 real**. Usa el mismo reparto del artículo con FreeRTOS: el PI en el núcleo 1 con máxima prioridad, liberado por un temporizador de 60 Hz que emula el cruce por cero; el gestor de demanda (forzado por el camino de admisión, el peor caso) y el EKF en el núcleo 0 con prioridad baja.
  1. Copiar `elc_core.h` dentro de `elc_bench/`.
  2. Abrir en Arduino IDE (núcleo ESP32 2.x o 3.x), elegir la placa ESP32 Dev Module y subir.
  3. Abrir el monitor serie a 115200 y dejarlo correr al menos 10 min.
  4. Copiar la última línea: WCET y media del PI, latencia de liberación del PI (media, mín., máx. y jitter), WCET y media del DSM y del EKF, y % de CPU de cada núcleo. Esas cifras van en la subsección "Real-time implementation" del artículo.
- `elc_esp32_pil.ino`: esqueleto PIL de v0.2. Pendiente: migrarlo a `elc_core.h`.
