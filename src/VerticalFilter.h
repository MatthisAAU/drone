#pragma once

#include <math.h>
#include <stdint.h>
#include "Types.h"
#include "AltitudeEstimator.h"

namespace itc {

// ============================================================================
// VERTICAL COMPLEMENTARY FILTER: fused height (sigmoid blend) + Madgwick a_z
// ============================================================================
// Second stage of the height estimator (option A: distance to whatever is below):
//
//   AltitudeEstimator  -> h_m   drift-free height (range + barometer, sigmoid);
//                               by default heightFastM, i.e. WITHOUT stage-1 low-passes
//   Madgwick attitude  -> a_z   fast vertical acceleration, but drifts when integrated
//   this filter        -> h, v  low frequencies from h_m, high frequencies from a_z
//
// Three states: height h, vertical velocity v, accelerometer bias b.
//   prediction  (every IMU step):  h += v*dt,  v += (a_z - b)*dt
//   correction  (measurement h_m): e = h_m - LP(h)   (LP only if h_m is the smoothed heightM)
//                                  h += k1*e*dt,  v += k2*e*dt,  b -= k3*e*dt
// LP(h) is only used with the smoothed heightM (useFastMeasurement = false): then h
// passes through the same first-order lag (tau = 0.1 s) as h_m, so like is compared
// with like. With heightFastM (default) there is no lag and LP(h) = h.
// With k1 = 3w, k2 = 3w^2, k3 = w^3 all three error poles lie at s = -w.
// Without bias estimation: k1 = 2w, k2 = w^2, k3 = 0 (the classic 2nd-order CF).
//
// Finite state machine (mode):
//   WaitForHeight --(valid measurement)--> Tracking
//   Tracking      --(no valid measurement)--> Coasting   (accelerometer only)
//   Coasting      --(valid measurement)--> Tracking
//   Coasting      --(longer than coastMaxUs)--> WaitForHeight (estimate invalid)
//   any           --(attitude invalid or tilt too large)--> WaitForHeight
//   Tracking: |e| > jumpResetM -> the surface below changed (box, step):
//             h is shifted by e at once instead of being pulled over slowly.
//
// Like AltitudeEstimator.h, this file contains no Arduino calls, so the same
// code runs in a desktop test with logged or simulated data.

constexpr float GRAVITY_MPS2 = 9.80665f;
constexpr float VF_DEG_TO_RAD = 0.017453292519943f;

// Vertical ("up") acceleration in m/s^2 from the Madgwick attitude and the
// filtered accelerometer. 0 when standing still or flying at constant speed.
// Uses the same axis signs as AttitudeEstimator::update(): (-ax, ay, az).
// The world vertical ("up") in the body frame (x forward, y left, z up,
// pitch > 0 = nose up, roll > 0 = right side down) is
//   g_b = [sin(pitch), cos(pitch)*sin(roll), cos(pitch)*cos(roll)],
// so the specific force along "up" is the dot product g_b . f_b, and
// a_z = g * (g_b . f_b - 1). The x sign of the sensor is flipped (-ax).
inline float verticalAccelMps2(const Attitude& attitude) {
  const float roll = attitude.rollDeg * VF_DEG_TO_RAD;
  const float pitch = attitude.pitchDeg * VF_DEG_TO_RAD;
  const float* a = attitude.filtered.accelG;
  const float upG = -a[0] * sinf(pitch)
      + a[1] * cosf(pitch) * sinf(roll)
      + a[2] * cosf(pitch) * cosf(roll);
  return (upG - 1.0f) * GRAVITY_MPS2;
}

enum class VerticalMode : uint8_t {
  WaitForHeight = 0,  // no usable height yet: output invalid
  Tracking = 1,       // prediction + correction with the fused height
  Coasting = 2,       // prediction only (short measurement gap)
};

struct VerticalFilterSettings {
  float omegaRadS = 2.0f;           // w: crossover between measurement and accelerometer
  bool estimateBias = true;         // 3rd state b (recommended: removes a_z offsets)
  float jumpResetM = 0.25f;         // |e| above this = new surface below -> re-centre
  uint32_t coastMaxUs = 500000;     // accelerometer alone for at most 0.5 s
  uint32_t measurementMaxAgeUs = 100000;  // a fused height older than this is "missing"
  float maxTiltDeg = 30.0f;         // above this, a_z is not trusted
  float maxBiasMps2 = 1.5f;         // clamp of the bias estimate
  float maxDtS = 0.02f;             // larger steps (stalls) are clamped
  // true: use AltitudeEstimate::heightFastM (stage 1 WITHOUT its low-passes).
  //       The filter itself smooths, so no lag has to be modelled.
  // false: use heightM (smoothed, delayed) and model its lag (measurementLagS).
  bool useFastMeasurement = true;
  float measurementLagS = 1.0f / config::ALT_RATE_K_PER_S;  // only used if useFast... = false

  float lagS() const { return useFastMeasurement ? 0.0f : measurementLagS; }

  float k1() const { return estimateBias ? 3.0f * omegaRadS : 2.0f * omegaRadS; }
  float k2() const { return estimateBias ? 3.0f * omegaRadS * omegaRadS : omegaRadS * omegaRadS; }
  float k3() const { return estimateBias ? omegaRadS * omegaRadS * omegaRadS : 0.0f; }
};

struct VerticalEstimate {
  float heightM = NAN;        // filtered distance to whatever is below. USE THIS.
  float velocityMps = 0;      // vertical speed, up positive
  float biasMps2 = 0;         // estimated accelerometer offset along "up"
  float accelUpMps2 = 0;      // a_z used in this step (before bias removal)
  float measurementM = NAN;   // fused height h_m used in this step (sigmoid blend)
  float innovationM = 0;      // e = h_m - h before the correction
  uint32_t resets = 0;        // number of surface-jump re-centres since start
  uint32_t sampleUs = 0;      // time of this step
  VerticalMode mode = VerticalMode::WaitForHeight;
  bool valid = false;         // heightM may be used
};

class VerticalComplementaryFilter {
 public:
  explicit VerticalComplementaryFilter(
      const VerticalFilterSettings& settings = VerticalFilterSettings())
      : settings_(settings) {}

  const VerticalEstimate& state() const { return out_; }
  const VerticalFilterSettings& settings() const { return settings_; }

  // Call on EVERY control cycle (1 kHz) with the newest attitude and the newest
  // AltitudeEstimator result. dtS = time since the previous call in seconds.
  const VerticalEstimate& update(const Attitude& attitude, const AltitudeEstimate& fused,
                                 float dtS, uint32_t nowUs) {
    const VerticalFilterSettings& s = settings_;
    const float dt = (dtS > 0.0f && dtS < s.maxDtS) ? dtS : (dtS > 0.0f ? s.maxDtS : 0.0f);

    // ---- 1. Inputs: is a_z trustworthy, is the fused height usable? ----
    const bool attitudeOk = attitude.valid
        && fabsf(attitude.rollDeg) <= s.maxTiltDeg && fabsf(attitude.pitchDeg) <= s.maxTiltDeg;
    const float accelUp = attitudeOk ? verticalAccelMps2(attitude) : 0.0f;
    const bool accelOk = attitudeOk && isfinite(accelUp);
    const float measurement = s.useFastMeasurement ? fused.heightFastM : fused.heightM;
    const bool measurementOk = fused.valid && isfinite(measurement)
        && uint32_t(nowUs - fused.sampleUs) <= s.measurementMaxAgeUs;

    out_.sampleUs = nowUs;
    out_.accelUpMps2 = accelOk ? accelUp : 0.0f;
    out_.measurementM = measurementOk ? measurement : NAN;
    out_.innovationM = 0.0f;

    // ---- 2. Finite state machine ----
    if (!accelOk) {
      // Without a trustworthy a_z the filter cannot predict: start again later.
      enter(VerticalMode::WaitForHeight);
      return publish();
    }

    switch (mode_) {
      case VerticalMode::WaitForHeight:
        if (measurementOk) {
          //