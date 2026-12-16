// =====================================================================
// elc_core.h - portable C++ core of the CP-ELC (v0.3). No Arduino deps,
// so the same code runs on the ESP32 and on a PC (host tests, PIL).
// Mirrors sim/controller.py (FastELC, DemandManager) and the EKF of
// sim/thermal_twin.py. STATUS: host-tested against Python (see
// test_core.cpp); NOT yet run on an ESP32.
// =====================================================================
#pragma once
#include <cmath>
#include <complex>
#include <cstdint>

namespace elc {
typedef std::complex<float> cpx;

// ---------------- PI + sigma-delta over a 5-stage binary bank ----------
struct PI {
  float fref = 60.f, Kp = 1200.f, Ki = 2400.f, Pmax = 6000.f;
  int nmax = 31; float lsb = 6000.f / 31.f;
  float integ = 0.f, sd = 0.f, cap = 0.f, holdLeft = 0.f;
  // motor start: remove dP at once and keep the command dP below its
  // pre-start value for `hold` s (released if f > fref + 0.5 Hz)
  void feedforward(float dP, float hold = 0.f) {
    cap = std::fmax(integ - dP, 0.f); integ = cap; holdLeft = hold;
  }
  int step(float f, float Ts) {
    float e = f - fref, u = Kp * e + integ;
    if ((u > 0 && u < Pmax) || (u >= Pmax && e < 0) || (u <= 0 && e > 0)) integ += Ki * e * Ts;
    u = std::fmin(std::fmax(u, 0.f), Pmax);
    if (holdLeft > 0.f) {
      holdLeft -= Ts;
      if (e < 0.5f) { u = std::fmin(u, cap); integ = std::fmin(integ, cap); }
    }
    float target = u + sd;
    int code = (int)std::lround(target / lsb);
    code = code < 0 ? 0 : (code > nmax ? nmax : code);
    sd = target - code * lsb;
    return code;
  }
};

// ---------------- Alternator Thevenin model (prediction) ---------------
struct Alt {
  float Ra = 0.10f, Xs = 0.35f, beta = 1.5f, Emax = 1.35f, fn = 60.f, kappa;
  Alt() { kappa = std::abs(cpx(1 + Ra, Xs)) - 1.f; }
  float V(cpx Y, float f = 60.f, int it = 8) const {
    cpx Z(Ra, Xs * f / fn); float den = std::abs(cpx(1, 0) + Z * Y), aY = std::abs(Y), I = 1, v = 0;
    for (int k = 0; k < it; k++) {
      float E = std::fmin(Emax, (1 + kappa * I) * std::pow(f / fn, beta));
      v = E / den; I = v * aY;
    }
    return v;
  }
  // stator current [pu] with load Yl plus a dump conductance that the ELC
  // adjusts to hold the generated active power at Ppu
  float I(cpx Y) const { return V(Y) * std::abs(Y); }
  float Irun(cpx Yl, float Ppu) const {
    float v = 1, I = 1;
    for (int k = 0; k < 8; k++) {
      float Gd = std::fmax(0.f, Ppu / (v * v) - Yl.real());
      cpx Y = Yl + cpx(Gd, 0); v = V(Y); I = v * std::abs(Y);
    }
    return I;
  }
};

// ---------------- Edge demand manager -----------------------------------
enum Kind : uint8_t { CRITICAL, FEEDER, DEFERRABLE };
struct Group { Kind kind; float prio, Pest, Prun, Qrun, tacc; cpx Yst, Yrun; bool on; float shedSince, lastOff;
               float blockUntil = -1; int fails = 0; float kCorr = 1; };

struct DSM {
  static const int NG = 6;   // 0 crit, 1-3 feeders, 4 pump, 5 mill
  Group g[NG];
  Alt alt;
  float reserve = 250, fShed = 59.3f, fFast = 58.5f, tRestore = 30, slot = 900;
  float vStall = 0.65f, tUV = 2.f, uvMargin = 0.6f, sMax = 1.05f, Sb = 5000;
  float lowCnt = 0, surCnt = 0, graceUntil = -1, ff = 0, ffHold = 0; int lastSlot = -1;
  int learnIdx = -1; float learnP = 0, learnT = 0;
  int lastStart = -1; float lastStartT = 0;     // start-failure back-off
  void startFailed(float t) {
    Group &m = g[lastStart]; m.fails++;
    m.blockUntil = t + 1800.f * (float)(1 << (m.fails - 1)); lastStart = -1;
    m.kCorr *= 1.25f;                            // model under-estimated the start
  }

  void sw(int i, bool st, float t, float Pc) {
    if (g[i].on == st) return;
    g[i].on = st; g[i].shedSince = st ? -1 : t; if (!st) g[i].lastOff = t;
    learnIdx = i; learnP = Pc; learnT = t;
  }
  // inputs: 1-s averages from the metering chip; Ycons, Ydump in pu
  void step(float t, float f, float Pd, float Pg, float Qg, cpx Ycons, cpx Ydump,
            const bool req[NG], bool conn) {
    float Pc = Pg - Pd, sur = Pd;
    if (lastStart >= 0 && t - lastStartT > 10) { g[lastStart].fails = 0; g[lastStart].kCorr = 1; lastStart = -1; }
    if (lastStart >= 0 && !conn) startFailed(t);
    if (!conn) { for (int i = 1; i < NG; i++) if (g[i].on) { g[i].on = false; g[i].shedSince = t; }
                 learnIdx = -1; lowCnt = surCnt = 0; graceUntil = t + 5; return; }
    if (learnIdx >= 0 && t - learnT >= 2) {
      float dP = std::fabs(Pc - learnP);
      if (dP > 30 && g[learnIdx].kind != DEFERRABLE)
        g[learnIdx].Pest = g[learnIdx].Pest > 0 ? 0.5f * (g[learnIdx].Pest + dP) : dP;
      learnIdx = -1;
    }
    for (int i = 4; i < NG; i++) if (!req[i]) g[i].on = false;
    bool grace = t < graceUntil;
    if (f < 57.5f || (!grace && f < fFast)) lowCnt = 99;
    else if (!grace && f < fShed && sur < reserve) lowCnt += 1;
    else lowCnt = 0;
    if (lowCnt >= 1) {
      int b = -1;
      for (int i = 1; i < NG; i++) if (g[i].on) {
        if (b < 0 || g[i].prio > g[b].prio ||
            (g[i].prio == g[b].prio && g[i].lastOff < g[b].lastOff)) b = i;
      }
      if (b >= 0) { if (lastStart >= 0) startFailed(t); sw(b, false, t, Pc); lowCnt = surCnt = 0; return; }
    }
    surCnt = (sur > reserve + 150 && f > 59.6f) ? surCnt + 1 : 0;
    if (surCnt >= tRestore && t >= 120) {
      for (int pass = 0; pass < NG; pass++) {
        int b = -1;   // next highest-priority waiting group not yet tried
        for (int i = 1; i < NG; i++) if (!g[i].on && req[i] && !(tried >> i & 1) &&
            (b < 0 || g[i].prio < g[b].prio)) b = i;
        if (b < 0) break;
        tried |= 1 << b;
        if (g[b].kind != DEFERRABLE) {
          if (sur <= (g[b].Pest > 0 ? g[b].Pest : 500) + reserve) continue;
          sw(b, true, t, Pc); surCnt = 0; break;
        }
        if (t < g[b].blockUntil) continue;                    // back-off
        if (sur <= g[b].Prun + reserve) continue;
        if (alt.Irun(Ycons + g[b].Yrun, Pg / Sb) > sMax) continue;   // current limit
        cpx Y0 = Ycons + Ydump, Yt = Y0 + g[b].Yst;
        float v = alt.V(Yt), tacc = g[b].tacc / std::fmax(v * v, 1e-3f);
        if (v < vStall || tacc > uvMargin * tUV) continue;    // UV-relay curve
        float v0 = alt.V(Y0), i = v * std::abs(Yt), i0 = v0 * std::abs(Y0);
        // extra shaft power of the start: terminal power + copper losses
        float Pneed = g[b].kCorr * ((v * v * Yt.real() - v0 * v0 * Y0.real()) * Sb
                                    + alt.Ra * (i * i - i0 * i0) * Sb);
        if (Pneed + reserve > sur) continue;                  // dump cannot cover it
        ff = std::fmax(0.f, Pneed + reserve);                 // feed-forward amount
        ffHold = 1.5f * tacc;                                 // ... and hold time
        sw(b, true, t, Pc); graceUntil = t + 4; surCnt = 0;
        lastStart = b; lastStartT = t; break;
      }
      tried = 0;
    }
    int s = (int)(t / slot);
    if (s != lastSlot) {
      lastSlot = s; int w = -1, n = -1;
      for (int i = 1; i <= 3; i++) {
        if (!g[i].on && (w < 0 || g[i].shedSince < g[w].shedSince)) w = i;
        if (g[i].on && (n < 0 || g[i].lastOff < g[n].lastOff)) n = i;
      }
      if (w >= 0 && n >= 0 && t - g[w].shedSince >= 0.9f * slot) {
        sw(n, false, t, Pc); g[w].on = true; g[w].shedSince = -1; learnIdx = -1;
      }
    }
  }
  uint32_t tried = 0;
};

// ---------------- Thermal twin EKF (3 states: Tw, Th, g_ha) --------------
struct ThermalEKF {
  float Cw = 8100, Ch = 27000, Rwh = 0.07f, Rcu20 = 386.f, Pfe = 150, alpha = 0.00393f;
  float x[3] = {50, 50, 20}, P[3][3] = {{100, 0, 0}, {0, 4, 0}, {0, 0, 25}};
  float Qn[3] = {0.05f, 0.01f, 1e-3f}, Rm = 0.09f;
  void step(float dt, float I, float Ta, float Th_meas) {
    float tw = x[0], th = x[1], g = x[2];
    float R = Rcu20 * (1 + alpha * (tw - 20)), Pcu = R * I * I, dP = Rcu20 * alpha * I * I;
    x[0] = tw + dt * (Pcu - (tw - th) / Rwh) / Cw;
    x[1] = th + dt * (Pfe + (tw - th) / Rwh - g * (th - Ta)) / Ch;
    float a = dt / (Rwh * Cw), b = dt / (Rwh * Ch);
    float F[3][3] = {{1 - a + dt * dP / Cw, a, 0}, {b, 1 - b - dt * g / Ch, -dt * (th - Ta) / Ch}, {0, 0, 1}};
    float FP[3][3] = {}, Pn[3][3] = {};
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) for (int k = 0; k < 3; k++) FP[i][j] += F[i][k] * P[k][j];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) { for (int k = 0; k < 3; k++) Pn[i][j] += FP[i][k] * F[j][k]; }
    for (int i = 0; i < 3; i++) Pn[i][i] += Qn[i];
    float S = Pn[1][1] + Rm, K[3] = {Pn[0][1] / S, Pn[1][1] / S, Pn[2][1] / S}, y = Th_meas - x[1];
    for (int i = 0; i < 3; i++) x[i] += K[i] * y;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) P[i][j] = Pn[i][j] - K[i] * Pn[1][j];
  }
  float Rha() const { return 1.f / x[2]; }
};
}  // namespace elc
