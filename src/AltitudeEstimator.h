#pragma once

#include <math.h>
#include <stdint.h>
#include "Config.h"
#include "Types.h"

namespace itc {

// HEIGHT FUSION, STAGE 1: range sensor (main) + barometer (bridges dropouts)
//
//   h = w * h_range + (1 - w) * h_baro_corrected
//   w = w_height(h_range) * q
//
// 1. Outlier filter     a single reading far away from the previous one is
//                       held back once; the next reading decides (new level
//                       or wrong echo). No rate limiter: fast real motion is
//                       checked against the IMU in stage 2 (VerticalFilter.h).
// 2. Offset tracking    while the range sensor is STEADY, the barometer is
//                       slowly aligned to it, so it is ready for a dropout.
// 3. Range weight q     1 while the range sensor delivers, 0 after a dropout,
//                       ramped so every hand-over is smooth.
// 4. Sigmoid w_height   near the end of the range the barometer takes over.
//
// No Arduino calls: the same code runs in a desktop test with logged data.

struct AltitudeFusionSettings {
  float jumpM = config::ALT_JUMP_M;
  float confirmTolM = config::ALT_CONFIRM_TOL_M;
  unsigned stableSamples = config::ALT_STABLE_SAMPLES;
  float stableRangeM = config::ALT_STABLE_RANGE_M;
  float qRampS = config::ALT_Q_RAMP_S;
  uint32_t rangeHoldUs = config::ALT_RANGE_HOLD_US;
  float baroTauS = config::ALT_BARO_TAU_S;
  float offsetTauS = config::ALT_OFFSET_TAU_S;
  float offsetTrackMaxM = config::ALT_OFFSET_TRACK_MAX_M;
  float h0M = config::ALT_H0_M;
  float kPerM = config::ALT_K_PER_M;
  uint32_t bridgeMaxUs = config::ALT_BRIDGE_MAX_US;   // 0 = unlimited
  uint32_t degradedAfterUs = config::ALT_DEGRADED_AFTER_US;
  // Range sensor back after a gap: q jumps straight back to 1 (no fade-in).
  // A fade-in made h_m SLIDE to the new value, so stage 2 saw a fake
  // climb/descent instead of a jump (logs CF009, CF012). A real difference is
  // now one jump in h_m, which stage 2 handles with its jump reset.
  // q still ramps DOWN smoothly when the range sensor drops out.
  bool resetQualityOnRestart = false;
  bool instantRangeReturn = true;
  // After a gap the FIRST reading is only used once the next reading confirms it
  // (within confirmTolM, at most rangeHoldUs later). Out of range, the Short mode
  // can report a single "valid" reading that is far too short (log NEW059: 0.09 m
  // at a true 2 m); with the instant return that pulled the whole estimate down.
  bool confirmAfterGap = true;
  // If that first reading is further than this from the present estimate (barometer
  // carried it), one more matching reading is required (3 instead of 2).
  float restartFarM = 0.5f;
};

// The estimator's result. NAN means "no usable number".
struct AltitudeEstimate {
  float heightM = NAN;        // Fused height (barometer part low-passed).
  float heightFastM = NAN;    // Same blend with the raw barometer. Input for stage 2.
  float rangeFiltM = NAN;     // Newest accepted range reading (after the outlier filter).
  float baroFiltM = NAN;      // Barometer altitude after its low-pass (absolute).
  float baroOffsetM = NAN;    // Barometer minus range sensor, learned while steady.
  float baroCorrM = NAN;      // Barometer aligned to the range sensor.
  float weightHeight = 0;     // Sigmoid part of the range weight.
  float quality = 0;          // Ramp part q of the range weight.
  float weight = 0;           // Final range weight w = weightHeight * quality.
  float spreadM = 0;          // max - min of the recent accepted range readings.
  uint32_t sampleUs = 0;      // When this estimate was last recalculated.
  uint32_t rangeAcceptedUs = 0;  // Last accepted range reading.
  bool rangeAccepted = false;    // The newest range reading was accepted.
  bool rangeActive = false;      // An accepted reading within rangeHoldUs.
  bool jumpPending = false;      // One far-away reading is waiting for confirmation.
  bool offsetTracking = false;   // The offset was updated in this step.
  bool bridging = false;         // Range inactive; barometer carries the estimate.
  bool degraded = false;         // Valid, but no range reading for degradedAfterUs:
                                 // barometer only, may have drifted.
  bool valid = false;            // heightM may be used.
};

class AltitudeEstimator {
 public:
  static constexpr unsigned MAX_HISTORY = 64;

  explicit AltitudeEstimator(const AltitudeFusionSettings& settings = AltitudeFusionSettings())
      : settings_(settings) {}

  const AltitudeEstimate& state() const { return state_; }

  // Call on every control cycle. Work is done only when the range sensor or the
  // barometer has delivered a NEW reading; otherwise the old estimate is returned.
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
        baroLp1_ = baroLp2_ = baro.altitudeM;  // start AT the first reading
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

    // ---- 2. Range sensor: status/tilt/distance already checked by RangeSensor ----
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
        && range_ < settings_.offsetTrackMaxM;
    if (offsetTracking) {
      const float target = baroLp2_ - range_;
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

    // ---- 4. Range weight q: 1 while active, 0 after a dropout, ramped ----
    const float qTarget = rangeActive ? 1.0f : 0.0f;
    const float dtStep = state_.sampleUs == 0 ? 0.0f : secondsBetween(state_.sampleUs, nowUs);
    const float qStep = dtStep / settings_.qRampS;
    if (settings_.instantRangeReturn && qTarget > quality_) {
      quality_ = qTarget;
    } else {
      quality_ += clampValue(qTarget - quality_, -qStep, qStep);
    }

    // ---- 5. Weighting and fusion ----
    const float weightHeight = rangeInit_
        ? 1.0f / (1.0f + expf(settings_.kPerM * (range_ - settings_.h0M))) : 0.0f;
    float weight = weightHeight * quality_;
    float height = NAN;
    float heightFast = NAN;
    bool valid = false;
    if (isfinite(baroCorr)) {
      height = weight * range_ + (1.0f - weight) * baroCorr;
      heightFast = weight * range_ + (1.0f - weight) * baroFast;
      const bool bridgeTooLong = settings_.bridgeMaxUs != 0 && !rangeActive
          && uint32_t(nowUs - lastRangeAcceptedUs_) > settings_.bridgeMaxUs;
      valid = isfinite(height) && !bridgeTooLong;
    } else if (rangeActive) {
      // Barometer not aligned yet (or missing): range sensor alone.
      weight = 1.0f;
      height = range_;
      heightFast = range_;
      valid = isfinite(height);
    }

    // ---- 6. Publish ----
    state_.heightM = valid ? height : NAN;
    state_.heightFastM = valid ? heightFast : NAN;
    state_.rangeFiltM = rangeInit_ ? range_ : NAN;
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
    state_.jumpPending = pending_;
    state_.offsetTracking = offsetTracking;
    state_.bridging = !rangeActive && valid;
    state_.degraded = valid && !rangeActive
        && uint32_t(nowUs - lastRangeAcceptedUs_) > settings_.degradedAfterUs;
    state_.valid = valid;
    return state_;
  }

 private:
  AltitudeFusionSettings settings_;
  AltitudeEstimate state_;

  float baroLp1_ = 0, baroLp2_ = 0, baroRaw_ = 0;
  bool baroInit_ = false;
  uint32_t lastBaroSampleUs_ = 0;

  float range_ = 0;          // newest accepted range reading
  bool rangeInit_ = false;
  uint32_t lastRangeSampleUs_ = 0;
  uint32_t lastRangeAcceptedUs_ = 0;

  bool pending_ = false;     // one far-away reading is held back
  bool restartPending_ = false;      // first reading after a gap, waiting for confirmation
  float restartPendingM_ = 0;
  uint32_t restartPendingUs_ = 0;
  unsigned restartPendingCount_ = 0;
  float pendingM_ = 0;

  float history_[MAX_HISTORY] = {};
  unsigned historyCount_ = 0, historyPos_ = 0;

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

  void accept(float heightM, uint32_t sampleUs) {
    range_ = heightM;
    lastRangeAcceptedUs_ = sampleUs;
    historyPush(heightM);
    pending_ = false;
  }

  // Single-outlier filter for one reading that RangeSensor accepted.
  // Returns true if the reading is used.
  bool processRangeReading(float heightM, uint32_t sampleUs) {
    const bool inHold = rangeInit_
        && uint32_t(sampleUs - lastRangeAcceptedUs_) <= settings_.rangeHoldUs;

    if (!inHold) {
      // (Re)start after a gap: wait for a second, matching reading (see confirmAfterGap).
      if (settings_.confirmAfterGap) {
        const bool matches = restartPending_
            && uint32_t(sampleUs - restartPendingUs_) <= settings_.rangeHoldUs
            && fabsf(heightM - restartPendingM_) <= settings_.confirmTolM;
        restartPendingCount_ = matches ? restartPendingCount_ + 1 : 1;
        restartPending_ = true;
        restartPendingM_ = heightM;
        restartPendingUs_ = sampleUs;
        const bool far = isfinite(state_.heightM)
            && fabsf(heightM - state_.heightM) > settings_.restartFarM;
        if (restartPendingCount_ < (far ? 3u : 2u)) return false;
        restartPending_ = false;
        restartPendingCount_ = 0;
      }
      rangeInit_ = true;
      historyClear();
      if (settings_.resetQualityOnRestart) quality_ = 0.0f;
      accept(heightM, sampleUs);
      return true;
    }

    if (fabsf(heightM - range_) > settings_.jumpM) {
      if (pending_ && fabsf(heightM - pendingM_) <= settings_.confirmTolM) {
        // Two readings agree: a new surface / level -> accept it.
        historyClear();
        historyPush(pendingM_);
        accept(heightM, sampleUs);
        return true;
      }
      // First far-away reading: hold it back once.
      pending_ = true;
      pendingM_ = heightM;
      return false;
    }

    accept(heightM, sampleUs);  // normal case, also fast motion
    return true;
  }
};

static_assert(config::ALT_STABLE_SAMPLES >= 5
              && config::ALT_STABLE_SAMPLES <= AltitudeEstimator::MAX_HISTORY,
              "ALT_STABLE_SAMPLES must be 5..64.");
static_assert(config::ALT_JUMP_M > config::ALT_CONFIRM_TOL_M,
              "ALT_JUMP_M must be larger than ALT_CONFIRM_TOL_M.");
static_assert(config::ALT_Q_RAMP_S > 0 && config::ALT_BARO_TAU_S > 0
              && config::ALT_OFFSET_TAU_S > 0, "Time constants must be positive.");

} // namespace itc