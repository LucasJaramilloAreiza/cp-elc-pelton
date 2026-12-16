// =====================================================================
// elc_bench.ino - timing benchmark of the CP-ELC core on a real ESP32,
// with the same task split proposed in the paper (FreeRTOS, two cores):
//   core 1, highest priority : PI + sigma-delta, released every grid cycle
//                              by the zero-crossing interrupt (emulated
//                              here by a 60 Hz hardware timer)
//   core 0, low priority     : demand manager every 1 s (forced through the
//                              worst-case admission path) and thermal EKF
// Reports every 60 s: WCET and mean of each task, PI release jitter
// (ISR -> PI task start) and CPU load of each core.
// No plant or sensors needed: only the board + USB cable.
// Copy ../elc_core.h next to this file. Arduino-ESP32 core 2.x or 3.x.
// Serial monitor at 115200 baud. Let it run >= 10 min and copy the last line.
// STATUS: written for the paper; NOT yet run on hardware.
// =====================================================================
#include <Arduino.h>
#include "elc_core.h"
using namespace elc;

PI pi; DSM dsm; ThermalEKF ekf;
hw_timer_t* tmr = nullptr;
TaskHandle_t hPI = nullptr, hSlow = nullptr;
volatile uint32_t isrTime = 0, tick = 0;
volatile int lastCode = 10; volatile float lastF = 60.f;

struct Stat {
  uint32_t n = 0, wcet = 0, best = 0xFFFFFFFF; uint64_t sum = 0;
  void add(uint32_t d) { n++; sum += d; if (d > wcet) wcet = d; if (d < best) best = d; }
  float mean() const { return n ? (float)sum / n : 0.f; }
};
Stat sPI, sJit, sDSM, sEKF;
volatile uint64_t busy0 = 0, busy1 = 0;

void IRAM_ATTR onTimer() {                     // emulates the zero-crossing ISR
  isrTime = micros(); tick++;
  BaseType_t hp = pdFALSE;
  vTaskNotifyGiveFromISR(hPI, &hp);
  if (hp) portYIELD_FROM_ISR();
}

void piTask(void*) {                           // core 1, highest priority
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint32_t start = micros();
    sJit.add(start - isrTime);                 // release latency
    float f = 60.f + 0.3f * sinf(tick * 0.01f) + 0.02f * (random(-100, 100) / 100.f);
    int code = pi.step(f, 1.f / f);
    uint32_t end = micros();
    sPI.add(end - start); busy1 += end - start;
    lastCode = code; lastF = f;
    if (tick % 60 == 0) xTaskNotifyGive(hSlow); // 1 s: wake the slow task
  }
}

void setupDSM() {
  float P[6] = {150, 1000, 1000, 1000, 750, 1500};
  for (int i = 0; i < 6; i++)
    dsm.g[i] = {i == 0 ? CRITICAL : (i < 4 ? FEEDER : DEFERRABLE), (float)(i == 0 ? 1 : (i < 4 ? 2 : i - 1)),
                P[i], P[i], 0, 0.5f, cpx(0, 0), cpx(0, 0), i < 4, -1, -1e9f};
  dsm.g[4].Yrun = cpx(0.15f, -0.132f); dsm.g[5].Yrun = cpx(0.30f, -0.225f);
  dsm.g[4].Qrun = 661;  dsm.g[4].Yst = cpx(0.5f, -0.866f) * 1.0f;
  dsm.g[5].Qrun = 1125; dsm.g[5].Yst = cpx(0.5f, -0.866f) * 1.87f;
  dsm.tRestore = 0;                            // force the admission path every call
}

void slowTask(void*) {                         // core 0, low priority
  uint32_t k = 0;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    bool req[6] = {1, 1, 1, 1, 1, 1};
    for (int i = 4; i < 6; i++) dsm.g[i].on = false;   // keep testing admission
    uint32_t a = micros();
    // 3 kW plant with 1 kW of consumers: worst case, all motor checks evaluated
    dsm.step(k + 200.f, lastF, lastCode * pi.lsb, 3000.f, 300.f, cpx(0.2f, -0.02f),
             cpx(lastCode / 31.f * 1.2f, 0), req, true);
    uint32_t b = micros(); sDSM.add(b - a); busy0 += b - a;
    // EKF runs every 60 s in operation; here every second for statistics
    a = micros();
    ekf.step(60.f, 1.0f, 25.f, 60.f + 0.3f * (random(-100, 100) / 100.f));
    b = micros(); sEKF.add(b - a); busy0 += b - a;
    k++;
  }
}

void setup() {
  Serial.begin(115200);
  setupDSM();
  ekf.x[2] = 20.f;
  xTaskCreatePinnedToCore(piTask, "pi", 4096, nullptr, configMAX_PRIORITIES - 1, &hPI, 1);
  xTaskCreatePinnedToCore(slowTask, "slow", 8192, nullptr, 2, &hSlow, 0);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  tmr = timerBegin(1000000);                   // 1 MHz
  timerAttachInterrupt(tmr, &onTimer);
  timerAlarm(tmr, 16667, true, 0);             // 60 Hz
#else
  tmr = timerBegin(0, 80, true);
  timerAttachInterrupt(tmr, &onTimer, true);
  timerAlarmWrite(tmr, 16667, true);
  timerAlarmEnable(tmr);
#endif
}

void loop() {                                  // core 1, priority 1: reporting only
  static uint32_t t0 = millis();
  delay(60000);
  float el = (millis() - t0) * 1e3f;           // elapsed [us]
  Serial.printf("t=%.0fs | PI mean %.1f WCET %u us | PI release latency mean %.1f min %u max %u us "
                "(jitter %u us) | DSM mean %.1f WCET %u us | EKF mean %.1f WCET %u us | "
                "CPU core1 %.3f%% core0 %.3f%%\n",
                el / 1e6f, sPI.mean(), sPI.wcet, sJit.mean(), sJit.best, sJit.wcet, sJit.wcet - sJit.best,
                sDSM.mean(), sDSM.wcet, sEKF.mean(), sEKF.wcet,
                100.f * busy1 / el, 100.f * busy0 / el);
}
