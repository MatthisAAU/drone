#pragma once

#include <math.h>
#include <stdint.h>
#include "Types.h"
#include "AltitudeEstimator.h"

namespace itc {

// Stage 2 of the height estimator: complementary filter.
//   input:  heightFastM from AltitudeEstimator (stage 1, no low-passes) + Madgwick attitude
//   output: height h, vertical velocity v, accelerometer bias b
//   predict: h += v*dt + a*dt^2/2,  v += a*dt,  a = a_z - b
//   correct: e = h_m - h;  h += k1*e*dt,  v += k2*e*dt,  b -= k3*e*dt
//   k1 = 3w, k2 = 3w^2, k3 = w^3 (all error poles at s = -w)
// Modes: WaitForHeight -> Tracking <-> Coasting (IMU only, max 0.5 s) -> WaitForHeight

constexpr float GRAVITY_MPS2 = 9.80665f;
constexpr float VF_DEG_TO_RAD = 0.017453292519943f;

// a_z = g * (g_b . f_b - 1),  g_b = [sin(pitch), cos(pitch)sin(roll), cos(pitch)cos(roll)]
// Body axes x forward, y left, z up; the sensor x sign is flipped (-ax).
inline float verticalAccelMps2(const Attitude& attitude) {
  const float roll = attitude.rollDeg * VF_DEG_TO_RAD;
  const float pitch = attitude.pitchDeg * VF_DEG_TO_RAD;
  const float* a = attitude.filtered.accelG;
  const float upG = -a[0] * sinf(pitch)
      + a[1] * cosf(pitch) * sinf(roll)
      + a[2] * cosf(pitch) * cosf(roll);
  return (upG - 1.0f) * GRAVITY_MPS2;
}

enum class VerticalMode : uint8_t { WaitForHeight = 0, Tracking = 1, Coasting = 2 };

struct VerticalFilterSettings {
  float omegaRadS = 2.0f;                 // crossover: below from h_m, above from a_z
  float jumpResetM = 0.25f;               // |e| larger = new surface below -> jump
  // Jump resets only while the range sensor carries h_m (weight >= this and
  // not bridging). While the barometer carries it, a large e is barometer
  // noise, not a new surface: then only the normal correction (log CF012).
  float jumpMinRangeWeight = 0.5f;
  // An error this large is never barometer noise but a wrong state (e.g. after a bad
  // reading): jump to h_m even while the barometer carries it (log NEW059).
  float bigJumpResetM = 1.0f;
  // While the range sensor does not carry h_m, do not learn the accelerometer bias
  // from the barometer (its drift would be learned as bias; NEW059 ran into the limit).
  bool freezeBiasWithoutRange = true;
  uint32_t coastMaxUs = 500000;           // IMU alone for at most 0.5 s
  uint32_t measurementMaxAgeUs = 100000;  // older fused height counts as missing
  float maxTiltDeg = 30.0f;               // above this a_z is not trusted
  float maxBiasMps2 = 1.5f;
  float maxDtS = 0.02f;                   // clamp dt after a stall

  float k1() const { return 3.0f * omegaRadS; }
  float k2() const { return 3.0f * omegaRadS * omegaRadS; }
  float k3() const { return omegaRadS * omegaRadS * omegaRadS; }
};

struct VerticalEstimate {
  float heightM = NAN;      // USE THIS
  float velocityMps = 0;    // up positive
  float biasMps2 = 0;
  float accelUpMps2 = 0;    // a_z of this step
  float measurementM = NAN; // h_m of this step
  float innovationM = 0;    // e = h_m - h
  uint32_t resets = 0;      // surface jumps since start
  uint32_t sampleUs = 0;
  VerticalMode mode = VerticalMode::WaitForHeight;
  bool valid = false;
  bool degraded = false;    // height carried by the barometer alone for a while
};

class VerticalComplementaryFilter {
 public:
  explicit VerticalComplementaryFilter(
      const VerticalFilterSettings& settings = VerticalFilterSettings())
      : settings_(settings) {}

  const VerticalEstimate& state() const { return out_; }
  const VerticalFilterSettings& settings() const { return settings_; }

  // Call every control cycle (1 kHz).
  const VerticalEstimate& update(const Attitude& attitude, const AltitudeEstimate& fused,
                                 float dtS, uint32_t nowUs) {
    const VerticalFilterSettings& s = settings_;
    const float dt = dtS <= 0.0f ? 0.0f : (dtS > s.maxDtS ? s.maxDtS : dtS);

    // 1. Inputs
    const bool tiltOk = attitude.valid
        && fabsf(attitude.rollDeg) <= s.maxTiltDeg && fabsf(attitude.pitchDeg) <= s.maxTiltDeg;
    const float accelUp = tiltOk ? verticalAccelMps2(attitude) : 0.0f;
    const bool accelOk = tiltOk && isfinite(accelUp);
    const float hm = fused.heightFastM;
    const bool measOk = fused.valid && isfinite(hm)
        && uint32_t(nowUs - fused.sampleUs) <= s.measurementMaxAgeUs;

    out_.sampleUs = nowUs;
    out_.accelUpMps2 = accelOk ? accelUp : 0.0f;
    out_.measurementM = measOk ? hm : NAN;
    out_.innovationM = 0.0f;
    out_.degraded = measOk && fused.degraded;

    // 2. Mode logic
    if (!accelOk) {
      mode_ = VerticalMode::WaitForHeight;
    } else if (mode_ == VerticalMode::WaitForHeight) {
      if (measOk) { h_ = hm; v_ = 0.0f; mode_ = VerticalMode::Tracking; }
    } else {
      predict(accelUp, dt);
      if (measOk) {
        mode_ = VerticalMode::Tracking;
        const bool rangeCarries = fused.weight >= s.jumpMinRangeWeight && !fused.bridging;
        correct(hm, dt, rangeCarries);
      } else if (mode_ == VerticalMode::Tracking) {
        mode_ = VerticalMode::Coasting;
        coastStartUs_ = nowUs;
      } else if (uint32_t(nowUs - coastStartUs_) > s.coastMaxUs) {
        mode_ = VerticalMode::WaitForHeight;
      }
    }

    // 3. Output
    out_.mode = mode_;
    out_.valid = mode_ != VerticalMode::WaitForHeight && isfinite(h_);
    out_.heightM = out_.valid ? h_ : NAN;
    out_.velocityMps = out_.valid ? v_ : 0.0f;
    out_.biasMps2 = b_;
    return out_;
  }

 private:
  VerticalFilterSettings settings_;
  VerticalEstimate out_;
  VerticalMode mode_ = VerticalMode::WaitForHeight;
  float h_ = 0.0f, v_ = 0.0f, b_ = 0.0f;
  uint32_t coastStartUs_ = 0;

  void predict(float accelUp, float dt) {
    const float a = accelUp - b_;
    h_ += v_ * dt + 0.5f * a * dt * dt;
    v_ += a * dt;
  }

  void correct(float hm, float dt, bool jumpAllowed) {
    const VerticalFilterSettings& s = settings_;
    const float e = hm - h_;
    out_.innovationM = e;
    if ((jumpAllowed && fabsf(e) > s.jumpResetM) || fabsf(e) > s.bigJumpResetM) {
      h_ = hm;  // new surface below (or wrong state): jump, keep v and b
      ++out_.resets;
      return;
    }
    h_ += s.k1() * e * dt;
    v_ += s.k2() * e * dt;
    if (jumpAllowed || !s.freezeBiasWithoutRange) b_ -= s.k3() * e * dt;
    if (b_ > s.maxBiasMps2) b_ = s.maxBiasMps2;
    if (b_ < -s.maxBiasMps2) b_ = -s.maxBiasMps2;
  }
};

} // namespace itc