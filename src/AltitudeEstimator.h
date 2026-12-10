#pragma once
 
#include <math.h>
#include <stdint.h>
#include "Config.h"
#include "Types.h"
 
namespace itc {
 

// HEIGHT FUSION: range sensor (main) + barometer (bridges dropouts)

// measures the distance to whatever is below the sensor.
//
//   h = w * h_range + (1 - w) * h_baro_corrected
//   w = w_height(h_range) * q
//
// 1. Jump rejection     single wrong echoes are ignored; a new surface below
//                       is accepted once it is confirmed by several readings.
// 2. Rate limiter       smooths the range sensor (tau 0.1 s, max 1 m/s).
// 3. Offset tracking    while the range sensor is STEADY, the barometer is
//                       slowly aligned to it, so it is ready for a dropout.
// 4. Quality factor q   trust depends on how much the range readings scatter;
//                       q changes slowly, so every hand-over is smooth.
// 5. Sigmoid w_height   near the end of the range the barometer takes over.
//
// Like HeightController.h, this file contains no Arduino calls, so exactly the
// same code can run in a desktop test with logged data.
// Developed and tested with an HC-SR04 + BMP280 bench setup (fusion v3).
 
// All tuning values in one record. The defaults come from Config.h section 10.
struct AltitudeFusionSettings {
  float rateKPerS = config::ALT_RATE_K_PER_S;
  float rateStepM = config::ALT_RATE_STEP_M;
  float jumpM = config::ALT_JUMP_M;
  unsigned persistSamples = config::ALT_PERSIST_SAMPLES;
  float persistTolM = config::ALT_PERSIST_TOL_M;
  unsigned stableSamples = config::ALT_STABLE_SAMPLES;
  float stableRangeM = config::ALT_STABLE_RANGE_M;
  float spreadGoodM = config::ALT_SPREAD_GOOD_M;
  float spreadBadM = config::ALT_SPREAD_BAD_M;
  float qRampS = config::ALT_Q_RAMP_S;
  uint32_t rangeHoldUs = config::ALT_RANGE_HOLD_US;
  float baroTauS = config::ALT_BARO_TAU_S;
  float offsetTauS = config::ALT_OFFSET_TAU_S;
  float offsetTrackMaxM = config::ALT_OFFSET_TRACK_MAX_M;
  float h0M = config::ALT_H0_M;
  float kPerM = config::ALT_K_PER_M;
  uint32_t bridgeMaxUs = config::ALT_BRIDGE_MAX_US;
  bool resetQualityOnRestart = true;  // fade the range sensor in again after a gap
};
 
// The estimator's result. NAN means "no usable number".
struct AltitudeEstimate {
  float heightM = NAN;        // Fused distance to whatever is below. USE THIS.
  float heightFastM = NAN;    // Same blend WITHOUT the low-passes (raw range after
                              // jump rejection, raw barometer). Input for stage 2 only.
  float rangeFiltM = NAN;     // Range sensor after jump rejection + rate limiter.
  float baroFiltM = NAN;      // Barometer altitude after its low-pass (absolute).
  float baroOffsetM = NAN;    // Barometer minus range sensor, learned while steady.
  float baroCorrM = NAN;      // Barometer aligned to the range sensor.
  float weightHeight = 0;     // Sigmoid part of the range weight.
  float quality = 0;          // Quality part q of the range weight.
  float weight = 0;           // Final range weight w = weightHeight * quality.
  float spreadM = 0;          // max - min of the recent accepted range readings.
  uint32_t sampleUs = 0;      // When this estimate was last recalculated.
  uint32_t rangeAcceptedUs = 0;  // Last accepted range reading.
  bool rangeAccepted = false;    // The newest range reading was accepted.
  bool rangeActive = false;      // An accepted reading within rangeHoldUs.
  bool jumpPending = false;      // A suspicious jump is waiting for confirmation.
  bool offsetTracking = false;   // The offset was updated in this step.
  bool bridging = false;         // Range inactive; barometer carries the estimate.
  bool valid = false;            // heightM may be used.
};
 
class AltitudeEstimator {
 public:
  static constexpr unsigned MAX_HISTORY = 64;
  static constexpr unsigned MAX_CANDIDATES = 16;
 
  explicit AltitudeEstimator(const AltitudeFusionSettings& settings = AltitudeFusionSettings())
      : settings_(settings) {}
 
  const AltitudeEstimate& state() const { return state_; }
 
  // Call on every control cycle. Work is done only when the range sensor or the
  // barometer has delivered a NEW reading; otherwise the old estimate is returned
  // unchanged. Repeated data is not new data.
  const AltitudeEstimate& update(const RangeState& range, const BarometerState& baro,
                                 uint32_t nowUs) {
    const bool newRange = range.started && range.sampleUs != 0
        && range.sampleUs != lastRangeSampleUs_;
    const bool newBaro = baro.valid && isfinite(baro.altitudeM)
        && baro.sampleUs != lastBaroSampleUs_;
    if (!newRange && !newBaro) {
      return state_;
    }
 
    // ---- 1. Barometer: 2nd-order low-pass (two equal time constants) ----
    if (newBaro) {
      if (!baroInit_) {
        // Start the filter AT the first reading, not at zero. The absolute
        // altitude does not matter: the offset removes it.
        baroLp1_ = baroLp2_ = baro.altitudeM;
        baroInit_ = true;
      } else {
        const float dtBaro = secondsBetween(lastBaroSampleUs_, baro.sampleUs);
        const float a = dtBaro / (settings_.baroTauS + dtBaro);
        baroLp1_ += a * (baro.altitudeM - baroLp1_);
        baroLp2_ += a * (baroLp1_ - baroLp2_);
      }
      baroRaw_ = baro.altitudeM;
      lastBaroSampleUs_ = baro.sampleUs;
    }
 
    // ---- 2. Range sensor: was the newest reading accepted by RangeSensor? ----
    // RangeSensor sets acceptedUs = sampleUs only for readings that passed its
    // status, tilt and distance checks. rawHeightM is already tilt-corrected.
    bool accepted = false;
    if (newRange) {
      lastRangeSampleUs_ = range.sampleUs;
      const bool rangeOk = range.acceptedUs == range.sampleUs && isfinite(range.rawHeightM);
      if (rangeOk) {
        accepted = processRangeReading(range.rawHeightM, range.sampleUs);
      }
    }
    const bool rangeActive = rangeInit_
        && uint32_t(nowUs - lastRangeAcceptedUs_) <= settings_.rangeHoldUs;
 
    // ---- 3. Offset tracking: only while the range sensor is steady ----
    const float spread = historySpread();
    const bool steady = historyCount_ >= settings_.stableSamples
        && spread <= settings_.stableRangeM;
    const bool offsetTracking = accepted && steady && baroInit_
        && rangeFilt_ < settings_.offsetTrackMaxM;
    if (offsetTracking) {
      const float target = baroLp2_ - rangeFilt_;
      if (!offsetInit_) {
        baroOffset_ = target;
        offsetInit_ = true;
      } else {
        const float dt = secondsBetween(previousTrackUs_, nowUs);
        baroOffset_ += dt / (settings_.offsetTauS + dt) * (target - baroOffset_);
      }
      previousTrackUs_ = nowUs;
    } else if (accepted) {
      previousTrackUs_ = nowUs;
    }
    const float baroCorr = offsetInit_ ? baroLp2_ - baroOffset_ : NAN;
    const float baroFast = offsetInit_ ? baroRaw_ - baroOffset_ : NAN;  // no low-pass
 
    // ---- 4. Quality factor q, ramped -> smooth hand-over ----
    float qTarget = 0.0f;
    if (rangeActive) {
      const float spreadForQ = historyCount_ >= 5 ? historyNoise() : 0.0f;
      qTarget = clampValue((settings_.spreadBadM - spreadForQ)
          / (settings_.spreadBadM - settings_.spreadGoodM), 0.0f, 1.0f);
    }
    const float dtStep = state_.sampleUs == 0 ? 0.0f : secondsBetween(state_.sampleUs, nowUs);
    const float qStep = dtStep / settings_.qRampS;
    quality_ += clampValue(qTarget - quality_, -qStep, qStep);
 
    // ---- 5. Weighting and fusion ----
    const float weightHeight = rangeInit_
        ? 1.0f / (1.0f + expf(settings_.kPerM * (rangeFilt_ - settings_.h0M))) : 0.0f;
    float weight = weightHeight * quality_;
    float height = NAN;
    float heightFast = NAN;
    bool valid = false;
    if (isfinite(baroCorr)) {
      // Normal case: both sources available.
      height = weight * rangeFilt_ + (1.0f - weight) * baroCorr;
      heightFast = weight * rangeRaw_ + (1.0f - weight) * baroFast;
      const bool bridgeTooLong = !rangeActive
          && uint32_t(nowUs - lastRangeAcceptedUs_) > settings_.bridgeMaxUs;
      valid = isfinite(height) && !bridgeTooLong;
    } else if (rangeActive) {
      // The barometer is not aligned yet (or missing): range sensor alone.
      weight = 1.0f;
      height = rangeFilt_;
      heightFast = rangeRaw_;
      valid = isfinite(height);
    }
 
    // ---- 6. Publish ----
    state_.heightM = height;
    state_.heightFastM = valid ? heightFast : NAN;
    state_.rangeFiltM = rangeInit_ ? rangeFilt_ : NAN;
    state_.baroFiltM = baroInit_ ? baroLp2_ : NAN;
    state_.baroOffsetM = offsetInit_ ? baroOffset_ : NAN;
    state_.baroCorrM = baroCorr;
    state_.weightHeight = weightHeight;
    state_.quality = quality_;
    state_.weight = weight;
    state_.spreadM = spread;
    state_.sampleUs = nowUs;
    state_.rangeAcceptedUs = lastRangeAcceptedUs_;
    state_.rangeAccepted = accepted;
    state_.rangeActive = rangeActive;
    state_.jumpPending = candidateCount_ > 0;
    state_.offsetTracking = offsetTracking;
    state_.bridging = !rangeActive && valid;
    state_.valid = valid;
    return state_;
  }
 
 private:
  AltitudeFusionSettings settings_;
  AltitudeEstimate state_;
 
  float baroLp1_ = 0, baroLp2_ = 0;
  bool baroInit_ = false;
  uint32_t lastBaroSampleUs_ = 0;
 
  float rangeFilt_ = 0;
  float rangeRaw_ = 0;   // newest accepted range reading, no rate limiter
  float baroRaw_ = 0;    // newest barometer altitude, no low-pass
  bool rangeInit_ = false;
  uint32_t lastRangeSampleUs_ = 0;
  uint32_t lastRangeAcceptedUs_ = 0;
 
  float history_[MAX_HISTORY] = {};
  unsigned historyCount_ = 0, historyPos_ = 0;
  float candidates_[MAX_CANDIDATES] = {};
  unsigned candidateCount_ = 0;
 
  float quality_ = 0;
  float baroOffset_ = 0;
  bool offsetInit_ = false;
  uint32_t previousTrackUs_ = 0;
 
  static float secondsBetween(uint32_t earlierUs, uint32_t laterUs) {
    return uint32_t(laterUs - earlierUs) * 1e-6f;
  }
 
  void historyClear() { historyCount_ = 0; historyPos_ = 0; }
 
  void historyPush(float value) {
    const unsigned size = settings_.stableSamples;
    history_[historyPos_] = value;
    historyPos_ = (historyPos_ + 1) % size;
    if (historyCount_ < size) ++historyCount_;
  }
 
  float historySpread() const {
    if (historyCount_ == 0) return 0.0f;
    float lo = history_[0], hi = history_[0];
    for (unsigned i = 1; i < historyCount_; ++i) {
      lo = fminf(lo, history_[i]);
      hi = fmaxf(hi, history_[i]);
    }
    return hi - lo;
  }
 
  // Jitter around a straight line through the recent readings.
  // A smooth climb gives ~0, real scatter or jumps give a large value.
  float historyNoise() const {
    const unsigned n = historyCount_;
    if (n < 3) return 0.0f;
    const unsigned size = settings_.stableSamples;
    const unsigned start = (n < size) ? 0 : historyPos_;  // index of the oldest reading
    // Fit a straight line y = a + b*i (least squares).
    float sumI = 0, sumY = 0, sumII = 0, sumIY = 0;
    for (unsigned i = 0; i < n; ++i) {
      const float y = history_[(start + i) % size];
      sumI += i; sumY += y; sumII += float(i) * i; sumIY += i * y;
    }
    const float denom = n * sumII - sumI * sumI;
    const float b = denom != 0.0f ? (n * sumIY - sumI * sumY) / denom : 0.0f;
    const float a = (sumY - b * sumI) / n;
    // max - min of the residuals
    float lo = 1e9f, hi = -1e9f;
    for (unsigned i = 0; i < n; ++i) {
      const float r = history_[(start + i) % size] - (a + b * i);
      lo = fminf(lo, r);
      hi = fmaxf(hi, r);
    }
    return hi - lo;
  }

  // Jump rejection + rate limiter for one reading that RangeSensor accepted.
  // Returns true if the reading was used directly (not held back as a candidate).
  bool processRangeReading(float heightM, uint32_t sampleUs) {
    const bool inHold = rangeInit_
        && uint32_t(sampleUs - lastRangeAcceptedUs_) <= settings_.rangeHoldUs;
 
    // Suspicious jump: collect candidates; accept the new level once confirmed.
    if (inHold && fabsf(heightM - rangeFilt_) > settings_.jumpM) {
      if (candidateCount_ > 0
          && fabsf(heightM - candidates_[candidateCount_ - 1]) > settings_.persistTolM) {
        candidateCount_ = 0;
      }
      candidates_[candidateCount_++] = heightM;
      if (candidateCount_ >= settings_.persistSamples) {
        float sum = 0.0f;
        for (unsigned i = 0; i < candidateCount_; ++i) sum += candidates_[i];
        rangeFilt_ = sum / candidateCount_;
        rangeRaw_ = rangeFilt_;  // confirmed new level
        historyClear();
        for (unsigned i = 0; i < candidateCount_; ++i) historyPush(candidates_[i]);
        candidateCount_ = 0;
        lastRangeAcceptedUs_ = sampleUs;
      }
      return false;
    }
    candidateCount_ = 0;
 
    if (!inHold) {
      // (Re)start after a gap: take the reading as it is, fade it in via q.
      rangeFilt_ = heightM;
      rangeRaw_ = heightM;
      rangeInit_ = true;
      historyClear();
      if (settings_.resetQualityOnRestart) quality_ = 0.0f;
    } else {
      const float dt = secondsBetween(lastRangeAcceptedUs_, sampleUs);
      const float error = clampValue(heightM - rangeFilt_,
                                     -settings_.rateStepM, settings_.rateStepM);
      rangeFilt_ += settings_.rateKPerS * error * dt;
      rangeRaw_ = heightM;
    }
    lastRangeAcceptedUs_ = sampleUs;
    historyPush(heightM);
    return true;
  }
};
 
static_assert(config::ALT_PERSIST_SAMPLES >= 1
              && config::ALT_PERSIST_SAMPLES <= AltitudeEstimator::MAX_CANDIDATES,
              "ALT_PERSIST_SAMPLES must be 1..16.");
static_assert(config::ALT_STABLE_SAMPLES >= 5
              && config::ALT_STABLE_SAMPLES <= AltitudeEstimator::MAX_HISTORY,
              "ALT_STABLE_SAMPLES must be 5..64.");
static_assert(config::ALT_SPREAD_BAD_M > config::ALT_SPREAD_GOOD_M,
              "ALT_SPREAD_BAD_M must be larger than ALT_SPREAD_GOOD_M.");
static_assert(config::ALT_Q_RAMP_S > 0 && config::ALT_BARO_TAU_S > 0
              && config::ALT_OFFSET_TAU_S > 0, "Time constants must be positive.");
 
} // namespace itc