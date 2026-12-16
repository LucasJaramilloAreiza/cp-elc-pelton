// Host test: g++ -O2 -std=c++17 test_core.cpp -o test_core && ./test_core
#include "elc_core.h"
#include <cstdio>
#include <vector>
#include <chrono>
using namespace elc;
int main() {
  // 1) PI + sigma-delta vs Python
  FILE* fp = fopen("tv_pi.csv", "r"); double f; int ref, n = 0, mism = 0; PI pi;
  while (fscanf(fp, "%lf,%d", &f, &ref) == 2) { int c = pi.step((float)f, 1.f / (float)f); if (c != ref) mism++; n++; }
  fclose(fp);
  printf("PI: %d samples, %d code mismatches vs Python\n", n, mism);
  // 2) EKF vs Python
  ThermalEKF ekf; ekf.Cw = 0.9f * 9000; ekf.Ch = 0.9f * 30000; ekf.x[2] = 1 / 0.05f;
  FILE* fi = fopen("tv_ekf_in.csv", "r"); FILE* fo = fopen("tv_ekf_out.csv", "r");
  double I, Ta, Th, d, tw, rha; int k = 0; double maxdR = 0, maxdT = 0;
  while (fscanf(fi, "%lf,%lf,%lf", &I, &Ta, &Th) == 3) {
    ekf.step(60.f, (float)I, (float)Ta, (float)Th);
    if (k % 10 == 0 && fscanf(fo, "%lf,%lf,%lf", &d, &tw, &rha) == 3 && d > 2) {
      maxdR = std::fmax(maxdR, std::fabs(ekf.Rha() - rha) / rha);
      maxdT = std::fmax(maxdT, std::fabs(ekf.x[0] - tw));
    }
    k++;
  }
  printf("EKF: %d steps, max |dR_ha| = %.3f %%, max |dT_w| = %.3f K vs Python (float32 vs float64)\n", k, 100 * maxdR, maxdT);
  // 3) DSM smoke test + host timing (NOT representative of the ESP32)
  DSM dsm; Alt a;
  float P[6] = {150, 1000, 1000, 1000, 750, 1500};
  for (int i = 0; i < 6; i++) dsm.g[i] = {i == 0 ? CRITICAL : (i < 4 ? FEEDER : DEFERRABLE), (float)(i == 0 ? 1 : (i < 4 ? 2 : i - 1)),
                                         P[i], P[i], 0, 0.5f, cpx(0, 0), cpx(0, 0), i < 4, -1, -1e9f};
  dsm.g[4].Qrun = 661; dsm.g[5].Qrun = 1125;
  dsm.g[4].Yrun = cpx(0.15f, -0.132f); dsm.g[5].Yrun = cpx(0.30f, -0.225f);
  dsm.g[4].Yst = cpx(0.5f, -0.866f) * 1.0f; dsm.g[5].Yst = cpx(0.5f, -0.866f) * 1.87f;
  bool req[6] = {1, 1, 1, 1, 1, 1};
  auto t0 = std::chrono::high_resolution_clock::now();
  int N = 100000;
  for (int i = 0; i < N; i++) dsm.step((float)i + 200.f, 60.f, 2500.f, 5000.f, 200.f, cpx(0.5f, -0.05f), cpx(0.5f, 0), req, true);
  auto t1 = std::chrono::high_resolution_clock::now();
  printf("DSM: mill on=%d pump on=%d after %d steps; host time %.2f us/step\n", dsm.g[5].on, dsm.g[4].on, N,
         std::chrono::duration<double, std::micro>(t1 - t0).count() / N);
  return (mism > n / 100) ? 1 : 0;
}
