#pragma once
#include <ADRC.h>
#include <cmath>

enum class BenchYawMode { Off, Heading, Rate };

// First-order rate plant with a two-state predictor ESO. The observer receives
// the allocated torque through AdrcController::commit after motor limiting.
inline itc::AdrcCoefficients makeBenchYawRateADRC(double wc, double keso, double b0, double ts) {
  itc::AdrcCoefficients p{};
  if (!(wc > 0 && keso > 0 && b0 > 0 && ts > 0)) return p;
  p.wc = wc;
  p.kESO = keso;
  p.wo = wc * keso;
  p.Ts = ts;
  p.b0 = b0;
  p.zCL = std::exp(-wc * ts);
  p.zESO = std::exp(-p.wo * ts);
  p.k1 = -std::expm1(-wc * ts) / ts;
  p.k1_over_b0 = p.k1 / b0;
  const double poleDelta = -std::expm1(-p.wo * ts);
  const double l1 = 2 * poleDelta;
  const double l2 = poleDelta * poleDelta / ts;
  p.alpha1 = -2 * p.zESO;
  p.alpha2 = p.zESO * p.zESO;
  p.beta1 = (p.k1 * l1 + l2) / b0;
  p.beta2 = (p.k1 * (ts * l2 - l1) - l2) / b0;
  p.gamma0 = -ts * p.k1;
  p.gamma1 = ts * (p.k1 + l2);
  p.valid = true;
  return p;
}
