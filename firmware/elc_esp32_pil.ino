// =====================================================================
// Cyber-physical ELC - ESP32 firmware skeleton (PIL mode)
// STATUS: DRAFT, NOT COMPILED NOR TESTED.
// v0.2: PI output -> 5-stage binary bank with sigma-delta (integral cycles),
//       Ts = measured period. The DSM below is still the v0.1 logic; port the
//       model-based motor admission (Thevenin prediction of start power and
//       voltage dip) from sim/controller.py before the PIL tests.
// Hardware watchdog: toggle WD_PIN in loop(); an external retriggerable
// monostable keeps the fail-safe NC contactor open only while pulses arrive.
//
// PIL protocol (one exchange per grid cycle, 921600 baud, ASCII lines):
//   PC  -> ESP32 : "M,<t_s>,<f_Hz>,<v_pu>,<Pcons_W>,<req_mill>,<req_pump>,<conn>\n"
//   ESP32 -> PC  : "C,<stage_code 0..31>,<relay_bits>,<exec_us>\n"
// relay_bits: b0 critical, b1..b3 feeders A..C, b4 pump, b5 mill
// In field mode replace readMeasurementsPIL() with zero-crossing ISR timing,
// ADC sampling of V/I and DS18B20 reads; replace writeActuators with TRIAC
// burst-firing and GPIO relays.
// =====================================================================
#include <Arduino.h>

// ---------------- PI frequency loop ----------------------------------
const float F_REF = 60.0f, KP = 1200.0f, KI = 2400.0f, PDMAX = 6000.0f;
const int NMAX = 31; const float LSB = PDMAX / NMAX;
const int WD_PIN = 2;
float integ = 0.0f, sdErr = 0.0f;

int piStep(float f, float Ts) {           // Ts = measured period [s]
  float e = f - F_REF;
  float u = KP * e + integ;
  if ((u > 0 && u < PDMAX) || (u >= PDMAX && e < 0) || (u <= 0 && e > 0)) integ += KI * e * Ts;
  u = constrain(u, 0.0f, PDMAX);
  float target = u + sdErr;               // sigma-delta / integral cycles
  int code = constrain((int)lroundf(target / LSB), 0, NMAX);
  sdErr = target - code * LSB;
  return code;                            // bit i drives SSR of stage i
}

// ---------------- Demand manager -------------------------------------
enum Kind { CRITICAL, FEEDER, DEFERRABLE };
struct Group { const char* name; uint8_t prio; Kind kind; float Pest; float inrush;
               bool on; float shedSince; float lastOff; };
Group G[6] = {
  {"critical", 1, CRITICAL,    0,    1.0, true,  -1, -1e9},
  {"feeder_A", 2, FEEDER,   1000,    1.0, true,  -1, -1e9},
  {"feeder_B", 2, FEEDER,   1000,    1.0, true,  -1, -1e9},
  {"feeder_C", 2, FEEDER,   1000,    1.0, true,  -1, -1e9},
  {"pump",     3, DEFERRABLE, 750,   2.0, false, -1, -1e9},
  {"mill",     4, DEFERRABLE, 1500,  1.8, false, -1, -1e9},
};
const float RESERVE = 250, F_SHED = 59.3, F_FAST = 58.5, T_RESTORE = 30, SLOT = 900;
float surplusCnt = 0, graceUntil = -1; int lastSlot = -1;
int learnIdx = -1; float learnP0 = 0, learnT = 0;

void switchGroup(int i, bool st, float t, float Pcons) {
  if (G[i].on == st) return;
  G[i].on = st;
  G[i].shedSince = st ? -1 : t;
  if (!st) G[i].lastOff = t;
  learnIdx = i; learnP0 = Pcons; learnT = t;
}

void dsmStep(float t, float fAvg, float dAvg, float v, float Pcons, bool reqMill, bool reqPump, bool conn) {
  float head = dAvg * PDMAX * v * v;
  bool req[6] = {true, true, true, true, reqPump, reqMill};
  if (!conn) {                       // sequenced black start after a trip
    for (int i = 1; i < 6; i++) if (G[i].on) { G[i].on = false; G[i].shedSince = t; }
    learnIdx = -1; surplusCnt = 0; graceUntil = t + 5; return;
  }
  if (learnIdx >= 0 && t - learnT >= 2) {     // learn group power
    float dP = fabsf(Pcons - learnP0);
    if (dP > 30) G[learnIdx].Pest = G[learnIdx].Pest > 0 ? 0.5f * (G[learnIdx].Pest + dP) : dP;
    learnIdx = -1;
  }
  for (int i = 4; i < 6; i++) if (!req[i]) G[i].on = false;
  bool grace = t < graceUntil;
  bool shed = (fAvg < 57.5f) || (!grace && (fAvg < F_FAST || (fAvg < F_SHED && head < RESERVE)));
  if (shed) {
    int best = -1;                     // lowest priority, deferrables first
    for (int i = 1; i < 6; i++) if (G[i].on &&
        (best < 0 || G[i].prio > G[best].prio)) best = i;
    if (best >= 0) { switchGroup(best, false, t, Pcons); surplusCnt = 0; return; }
  }
  surplusCnt = (head > RESERVE + 150 && fAvg > 59.6f) ? surplusCnt + 1 : 0;
  if (surplusCnt >= T_RESTORE) {
    int best = -1;
    for (int i = 1; i < 6; i++) if (!G[i].on && req[i] &&
        (best < 0 || G[i].prio < G[best].prio)) best = i;
    if (best >= 0 && head > G[best].Pest * G[best].inrush + RESERVE) {
      switchGroup(best, true, t, Pcons);
      if (G[best].kind == DEFERRABLE) graceUntil = t + 3;
      surplusCnt = 0;
    }
  }
  int slot = (int)(t / SLOT);             // TDMA-like feeder rotation
  if (slot != lastSlot) {
    lastSlot = slot;
    int off = -1, nxt = -1;
    for (int i = 1; i <= 3; i++) {
      if (!G[i].on && (off < 0 || G[i].shedSince < G[off].shedSince)) off = i;
      if (G[i].on && (nxt < 0 || G[i].lastOff < G[nxt].lastOff)) nxt = i;
    }
    if (off >= 0 && nxt >= 0 && t - G[off].shedSince >= 0.9f * SLOT) {
      switchGroup(nxt, false, t, Pcons);   // open first, then close
      G[off].on = true; G[off].shedSince = -1; learnIdx = -1;
    }
  }
}

// ---------------- Main loop (PIL) ------------------------------------
float accF = 0, accD = 0, accV = 0, accP = 0; int accN = 0; float lastDsm = 0;

void setup() { Serial.begin(921600); pinMode(WD_PIN, OUTPUT); }

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  if (!line.startsWith("M,")) return;
  uint32_t t0 = micros();
  float t, f, v, Pc; int rm, rp, cn;
  sscanf(line.c_str(), "M,%f,%f,%f,%f,%d,%d,%d", &t, &f, &v, &Pc, &rm, &rp, &cn);
  int code = piStep(f, 1.0f / f);
  float d = code / (float)NMAX;
  digitalWrite(WD_PIN, !digitalRead(WD_PIN));   // heartbeat for hardware watchdog
  accF += f; accD += d; accV += v; accP += Pc; accN++;
  if (t - lastDsm >= 1.0f) {
    dsmStep(t, accF / accN, accD / accN, accV / accN, accP / accN, rm, rp, cn);
    accF = accD = accV = accP = 0; accN = 0; lastDsm = t;
  }
  uint8_t bits = 0;
  for (int i = 0; i < 6; i++) if (G[i].on) bits |= (1 << i);
  uint32_t dt = micros() - t0;
  Serial.printf("C,%d,%u,%lu\n", code, bits, (unsigned long)dt);
}
